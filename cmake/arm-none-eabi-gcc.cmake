set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Auto-discover arm-none-eabi-gcc on PATH or standard Windows/Linux/macOS locations
file(GLOB _ARM_GCC_WIN_DIRS
    "C:/Program Files/Arm/GNU Toolchain*/*/bin"
    "C:/Program Files (x86)/Arm/GNU Toolchain*/*/bin"
    "C:/Program Files (x86)/Arm GNU Toolchain*/*/bin"
    "C:/Program Files/Arm GNU Toolchain*/*/bin"
    "C:/Program Files (x86)/Arm GNU Toolchain*/bin"
    "C:/Program Files/Arm GNU Toolchain*/bin"
    "C:/Program Files (x86)/GNU Arm Embedded Toolchain/*/bin"
    "C:/Program Files/GNU Arm Embedded Toolchain/*/bin"
)
find_program(ARM_GCC_EXECUTABLE
    NAMES arm-none-eabi-gcc
    HINTS ${_ARM_GCC_WIN_DIRS} /usr/bin /opt/homebrew/bin /opt/arm-gnu-toolchain/bin
    REQUIRED
)
get_filename_component(ARM_TOOLCHAIN_BIN "${ARM_GCC_EXECUTABLE}" DIRECTORY)
if(CMAKE_HOST_WIN32)
    set(_OWT_EXE ".exe")
else()
    set(_OWT_EXE "")
endif()

set(CMAKE_C_COMPILER   "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-gcc${_OWT_EXE}")
set(CMAKE_CXX_COMPILER "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-g++${_OWT_EXE}")
set(CMAKE_ASM_COMPILER "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-gcc${_OWT_EXE}")
set(CMAKE_OBJCOPY      "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-objcopy${_OWT_EXE}")
set(CMAKE_OBJDUMP      "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-objdump${_OWT_EXE}")
set(CMAKE_SIZE         "${ARM_TOOLCHAIN_BIN}/arm-none-eabi-size${_OWT_EXE}")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
