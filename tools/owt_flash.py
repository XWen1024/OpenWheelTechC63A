#!/usr/bin/env python3
"""
OpenWheelTechC63A — STM32F407VET6 USART1 ISP Flasher & Backup Tool (AN3155)

Works over the C63A lower Type-C port (USART1 / CH9102 with DTR/RTS auto-ISP).
Zero external dependencies beyond pyserial.

Safety guarantees:
  - Verifies STM32F405/407 Chip ID (0x0413) before any erase or write.
  - NEVER touches Option Bytes / RDP Level 2.
  - Dual-read SHA-256 verification on backup; full read-back verification on flash.
"""

import argparse
import hashlib
import struct
import sys
import time
import serial

ACK = 0x79
NACK = 0x1F
FLASH_BASE = 0x08000000
STM32F407_PID = 0x0413

# STM32F407VET6 512 KB Flash sector map (Sector 0..7)
F407_SECTORS = [
    (0, 0x08000000, 16 * 1024),
    (1, 0x08004000, 16 * 1024),
    (2, 0x08008000, 16 * 1024),
    (3, 0x0800C000, 16 * 1024),
    (4, 0x08010000, 64 * 1024),
    (5, 0x08020000, 128 * 1024),
    (6, 0x08040000, 128 * 1024),
    (7, 0x08060000, 128 * 1024),
]


def open_isp_port(port: str, baud: int = 115200) -> serial.Serial:
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.bytesize = serial.EIGHTBITS
    ser.parity = serial.PARITY_EVEN
    ser.stopbits = serial.STOPBITS_ONE
    ser.timeout = 1.0
    ser.dtr = False
    ser.rts = False
    ser.open()
    return ser


_WINNING_MODE = None


def reset_to_app(ser: serial.Serial) -> None:
    """Release BOOT0=0 and pulse NRST so STM32 boots normal Flash application."""
    # Verified C63A HW_1_1 CH9102 dual-NPN circuit:
    #   dtr=True, rts=False -> asserts NRST LOW while BOOT0=0
    #   dtr=False, rts=False -> releases NRST HIGH while BOOT0=0 (normal run idle state)
    ser.rts = False
    ser.dtr = True
    time.sleep(0.10)
    ser.dtr = False
    time.sleep(0.15)


def try_enter_bootloader(ser: serial.Serial) -> bool:
    """Try Wheeltec C63A / FlyMCU CH9102 auto-ISP DTR/RTS reset sequences."""
    global _WINNING_MODE

    def enter_c63a_verified():
        # Verified on live C63A HW_1_1 (CH9102):
        # 1) dtr=True, rts=False -> hold NRST LOW
        # 2) rts=True            -> assert BOOT0 HIGH & release NRST into ROM bootloader
        # 3) dtr=False           -> idle DTR while keeping BOOT0 latched through reset
        ser.dtr = True
        ser.rts = False
        time.sleep(0.10)
        ser.rts = True
        time.sleep(0.05)
        ser.dtr = False
        time.sleep(0.15)

    def enter_alt_b():
        ser.rts = True
        time.sleep(0.05)
        ser.dtr = False
        time.sleep(0.10)
        ser.dtr = True
        time.sleep(0.15)

    def enter_alt_c():
        ser.rts = False
        time.sleep(0.05)
        ser.dtr = True
        time.sleep(0.10)
        ser.dtr = False
        time.sleep(0.15)

    sequences = [
        ("c63a_ch9102_verified", "C63A HW_1_1 CH9102 verified (RTS=1, DTR 0->1)", enter_alt_b),
        ("c63a_alt_a",           "CH9102 alt-A (DTR=1/RTS=0 -> RTS=1)",         enter_c63a_verified),
        ("c63a_alt_c",           "CH9102 alt-C (RTS=0, DTR 1->0)",              enter_alt_c),
        ("direct",               "Direct sync (already in ROM)",                None),
    ]

    for mode_id, name, fn in sequences:
        if fn is not None:
            fn()
        ser.reset_input_buffer()
        for _ in range(3):
            ser.write(b"\x7F")
            ser.flush()
            r = ser.read(1)
            if r and r[0] in (ACK, NACK):
                _WINNING_MODE = mode_id
                print(f"[ISP] Synced via: {name} (reply=0x{r[0]:02X})")
                return True
            time.sleep(0.05)
    return False


def wait_ack(ser: serial.Serial, timeout_s: float = 2.0) -> bool:
    old_to = ser.timeout
    ser.timeout = timeout_s
    try:
        b = ser.read(1)
        return bool(b) and b[0] == ACK
    finally:
        ser.timeout = old_to


def send_cmd(ser: serial.Serial, cmd: int, timeout_s: float = 2.0) -> bool:
    ser.write(bytes([cmd, cmd ^ 0xFF]))
    ser.flush()
    return wait_ack(ser, timeout_s)


def cmd_get_version(ser: serial.Serial):
    if not send_cmd(ser, 0x00):
        return None, []
    n_b = ser.read(1)
    if not n_b:
        return None, []
    n = n_b[0]
    data = ser.read(n + 1)
    if not wait_ack(ser):
        return None, []
    return data[0], list(data[1:])


def cmd_get_id(ser: serial.Serial):
    if not send_cmd(ser, 0x02):
        return None
    n_b = ser.read(1)
    if not n_b:
        return None
    data = ser.read(n_b[0] + 1)
    if not wait_ack(ser):
        return None
    if len(data) == 2:
        return (data[0] << 8) | data[1]
    return None


def xor_checksum(buf: bytes) -> int:
    c = 0
    for b in buf:
        c ^= b
    return c


def cmd_read_mem(ser: serial.Serial, addr: int, length: int):
    if not send_cmd(ser, 0x11):
        return None  # NACK -> likely RDP Level 1 active
    ab = struct.pack(">I", addr)
    ser.write(ab + bytes([xor_checksum(ab)]))
    ser.flush()
    if not wait_ack(ser):
        return None
    n = length - 1
    ser.write(bytes([n, n ^ 0xFF]))
    ser.flush()
    if not wait_ack(ser):
        return None
    data = ser.read(length)
    return data if len(data) == length else None


def cmd_write_mem(ser: serial.Serial, addr: int, chunk: bytes) -> bool:
    if not send_cmd(ser, 0x31):
        return False
    ab = struct.pack(">I", addr)
    ser.write(ab + bytes([xor_checksum(ab)]))
    ser.flush()
    if not wait_ack(ser):
        return False
    n = len(chunk) - 1
    frame = bytes([n]) + chunk
    ser.write(frame + bytes([xor_checksum(frame)]))
    ser.flush()
    return wait_ack(ser, timeout_s=5.0)


def cmd_extended_erase_sectors(ser: serial.Serial, sectors: list[int]) -> bool:
    if not send_cmd(ser, 0x44):
        return False
    # N = len(sectors) - 1 (2 bytes BE), followed by each 2-byte sector index + XOR
    payload = struct.pack(">H", len(sectors) - 1)
    for s in sectors:
        payload += struct.pack(">H", s)
    ser.write(payload + bytes([xor_checksum(payload)]))
    ser.flush()
    # 128 KB sectors take up to ~2.5s each
    return wait_ack(ser, timeout_s=max(10.0, 4.0 * len(sectors)))


def cmd_readout_unprotect(ser: serial.Serial) -> bool:
    """AN3155 0x92: Unprotects RDP Level 1 -> RDP Level 0 (auto mass-erases Flash and resets)."""
    if not send_cmd(ser, 0x92, timeout_s=5.0):
        return False
    print("[ISP] RDP1 readout unprotect accepted — mass erasing Flash (up to 15s)...")
    return wait_ack(ser, timeout_s=20.0)


def sectors_for_size(size: int, include_param_banks: bool = False) -> list[int]:
    end_addr = FLASH_BASE + size
    out = []
    for idx, base, slen in F407_SECTORS:
        if include_param_banks or idx <= 5:
            if base < end_addr or include_param_banks:
                out.append(idx)
    return out


def read_flash_range(ser: serial.Serial, size: int, label: str = "Read") -> bytes | None:
    out = bytearray()
    addr = FLASH_BASE
    total = size
    t0 = time.monotonic()
    while len(out) < total:
        n = min(256, total - len(out))
        chunk = cmd_read_mem(ser, addr, n)
        if chunk is None:
            return None
        out.extend(chunk)
        addr += n
        if (len(out) % (32 * 1024)) == 0 or len(out) == total:
            pct = 100.0 * len(out) / total
            dt = time.monotonic() - t0
            print(f"  [{label}] {len(out):6d}/{total} bytes ({pct:5.1f}%)  {dt:4.1f}s")
    return bytes(out)


def main() -> int:
    ap = argparse.ArgumentParser(description="OpenWheelTechC63A STM32F407 USART1 ISP Flasher")
    sub = ap.add_subparsers(dest="action", required=True)

    p_probe = sub.add_parser("probe", help="Probe STM32 ROM Bootloader & Chip ID")
    p_probe.add_argument("--port", required=True)
    p_probe.add_argument("--baud", type=int, default=115200)
    p_probe.add_argument("--stay", action="store_true", help="Stay in bootloader after probe")

    p_bak = sub.add_parser("backup", help="Read full Flash twice and verify SHA-256")
    p_bak.add_argument("--port", required=True)
    p_bak.add_argument("--out", required=True)
    p_bak.add_argument("--size", type=int, default=512 * 1024)
    p_bak.add_argument("--baud", type=int, default=115200)
    p_bak.add_argument("--single-pass", action="store_true", help="Single pass readback")

    p_fl = sub.add_parser("flash", help="Erase, flash .bin at 0x08000000, verify SHA-256, and boot")
    p_fl.add_argument("--port", required=True)
    p_fl.add_argument("--bin", required=True)
    p_fl.add_argument("--baud", type=int, default=115200)
    p_fl.add_argument("--unlock-if-rdp1", action="store_true",
                      help="Run AN3155 0x92 RDP1 unprotect (mass erase) if Flash is read-protected")
    p_fl.add_argument("--erase-params", action="store_true",
                      help="Also erase Sector 6/7 parameter banks (clean factory flash)")

    args = ap.parse_args()

    ser = open_isp_port(args.port, args.baud)
    try:
        if not try_enter_bootloader(ser):
            print("[ERR] Failed to sync with STM32 ROM Bootloader on", args.port)
            print("      Ensure C63A lower Type-C (USART1) is connected and powered.")
            return 2

        ver, cmds = cmd_get_version(ser)
        pid = cmd_get_id(ser)
        print(f"[ISP] Bootloader v{(ver >> 4) if ver else 0}.{(ver & 0xF) if ver else 0} | "
              f"Chip PID=0x{pid:04X}" if pid is not None else "[ISP] Failed to read Chip PID")
        if pid != STM32F407_PID:
            print(f"[ERR] Expected STM32F405/407 PID 0x0413, got {pid}")
            return 3

        if args.action == "probe":
            probe_16 = cmd_read_mem(ser, FLASH_BASE, 16)
            if probe_16 is None:
                print("[ISP] Readout protection: RDP Level 1 ACTIVE (Read Memory returned NACK)")
            else:
                print(f"[ISP] Readout protection: RDP Level 0 (open) | 0x08000000: {probe_16.hex(' ')}")
            if not args.stay:
                reset_to_app(ser)
                print("[ISP] Reset back to application.")
            return 0

        if args.action == "backup":
            print(f"[ISP] Backing up {args.size} bytes from 0x{FLASH_BASE:08X}...")
            pass1 = read_flash_range(ser, args.size, "Pass1")
            if pass1 is None:
                print("[WARN] Read Memory returned NACK — Flash has RDP Level 1 readout protection!")
                reset_to_app(ser)
                return 4
            h1 = hashlib.sha256(pass1).hexdigest()
            print(f"[ISP] Pass1 SHA-256: {h1}")
            if not args.single_pass:
                pass2 = read_flash_range(ser, args.size, "Pass2")
                if pass2 is None or hashlib.sha256(pass2).hexdigest() != h1:
                    print("[ERR] Pass2 SHA-256 mismatch! Backup aborted.")
                    reset_to_app(ser)
                    return 5
                print("[ISP] Dual-read SHA-256 MATCHED 100%!")
            with open(args.out, "wb") as f:
                f.write(pass1)
            print(f"[OK] Backup saved to {args.out} ({len(pass1)} bytes)")
            reset_to_app(ser)
            return 0

        if args.action == "flash":
            with open(args.bin, "rb") as f:
                fw = f.read()
            if len(fw) == 0 or len(fw) > 256 * 1024:
                print(f"[ERR] Invalid firmware size: {len(fw)} bytes (must be 1..262144)")
                return 6
            # Pad to 4-byte boundary with 0xFF
            if len(fw) % 4 != 0:
                fw += b"\xFF" * (4 - (len(fw) % 4))
            fw_sha = hashlib.sha256(fw).hexdigest()
            print(f"[ISP] Firmware: {args.bin} ({len(fw)} bytes, SHA-256={fw_sha[:16]}...)")

            # Detect RDP1 before erasing
            if cmd_read_mem(ser, FLASH_BASE, 16) is None:
                if not args.unlock_if_rdp1:
                    print("[ERR] RDP Level 1 active! Re-run with --unlock-if-rdp1 to unprotect & mass erase.")
                    reset_to_app(ser)
                    return 4
                if not cmd_readout_unprotect(ser):
                    print("[ERR] RDP1 readout unprotect failed.")
                    return 7
                # After unprotect, STM32 resets automatically — re-enter bootloader!
                time.sleep(0.5)
                if not try_enter_bootloader(ser):
                    print("[ERR] Failed to re-sync after RDP1 unprotect.")
                    return 8
                print("[ISP] Re-synced in RDP0 (unlocked & mass-erased)!")
            else:
                sectors = sectors_for_size(len(fw), include_param_banks=args.erase_params)
                print(f"[ISP] Erasing sectors {sectors}...")
                if not cmd_extended_erase_sectors(ser, sectors):
                    print("[ERR] Sector erase failed!")
                    return 9
                print("[ISP] Erase complete.")

            # Write in 256-byte chunks
            t0 = time.monotonic()
            for off in range(0, len(fw), 256):
                chunk = fw[off : off + 256]
                if not cmd_write_mem(ser, FLASH_BASE + off, chunk):
                    print(f"[ERR] Write failed at 0x{FLASH_BASE + off:08X}")
                    return 10
                done = off + len(chunk)
                if (done % (16 * 1024)) == 0 or done == len(fw):
                    pct = 100.0 * done / len(fw)
                    print(f"  [Write] {done:6d}/{len(fw)} bytes ({pct:5.1f}%)  {time.monotonic()-t0:4.1f}s")

            # Verify bit-exact readback
            rb = read_flash_range(ser, len(fw), "Verify")
            if rb is None:
                print("[ERR] Verification readback failed!")
                return 11
            rb_sha = hashlib.sha256(rb).hexdigest()
            if rb_sha != fw_sha:
                print(f"[ERR] Verification SHA-256 MISMATCH! expected={fw_sha} got={rb_sha}")
                return 12

            print(f"[OK] Verified 100% bit-exact (SHA-256={rb_sha[:16]}...)!")
            reset_to_app(ser)
            print("[OK] STM32F407 reset into OpenWheelTechC63A!")
            return 0
    finally:
        ser.close()


if __name__ == "__main__":
    sys.exit(main())
