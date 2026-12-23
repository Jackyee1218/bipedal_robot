cmake_minimum_required(VERSION 3.17)

set(PICO_BOARD mango_x4 CACHE STRING "Board")
set(PICO_PLATFORM rp2350-arm-s CACHE STRING "Platform")
set(PICO_CYW43_SUPPORTED 1)
set(PICO_NO_PICOTOOL 1)
list(APPEND PICO_BOARD_HEADER_DIRS "${CMAKE_CURRENT_LIST_DIR}/../boards")
include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")

project(mango_rm2_diagnostic C CXX ASM)
pico_sdk_init()

include("${CMAKE_CURRENT_LIST_DIR}/../xbox_ble.cmake")
add_executable(mango_rm2_diagnostic)
add_xbox_ble(mango_rm2_diagnostic)
target_compile_options(mango_rm2_diagnostic PRIVATE -Wall -Wextra)
target_compile_definitions(mango_rm2_diagnostic PRIVATE
    PICO_STACK_SIZE=0x1000
    PICO_STDIO_USB_ENABLE_RESET_VIA_BAUD_RATE=1
    USBD_PRODUCT="MANGO X4 RM2 DIAGNOSTIC")
target_link_libraries(mango_rm2_diagnostic PRIVATE pico_stdlib)
pico_enable_stdio_usb(mango_rm2_diagnostic 1)
pico_enable_stdio_uart(mango_rm2_diagnostic 0)
pico_add_extra_outputs(mango_rm2_diagnostic)
