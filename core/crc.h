#ifndef OWT_CRC_H
#define OWT_CRC_H

#include <stdint.h>
#include <stddef.h>

uint8_t  owt_bcc_xor(const uint8_t *data, size_t len);
uint16_t owt_crc16_ccitt(const uint8_t *data, size_t len);
uint32_t owt_crc32_ieee(const uint8_t *data, size_t len);

#endif /* OWT_CRC_H */
