# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD seeed_xiao_rp2350 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(pico_flexray VERSION 0.2.1 LANGUAGES C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(pico_flexray
     src/main.c
     src/flexray_frame.c
     src/panda_usb.c
     src/usb_descriptors.c
     src/flexray_bss_streamer.c
     src/flexray_fowarder_with_injector.c
     src/flexray_fifo.c
     src/tcan4550.c
     src/canfd_link.c
     src/box_state.c
     src/ota.c
     src/log_stream.c
     src/inventory.c
     )

pico_set_program_name(pico_flexray "pico_flexray")
pico_set_program_version(pico_flexray "${PROJECT_VERSION}")

# A/B OTA
math(EXPR FW_BINARY_MINOR "${PROJECT_VERSION_MINOR} * 256 + ${PROJECT_VERSION_PATCH}")
pico_set_binary_version(pico_flexray MAJOR ${PROJECT_VERSION_MAJOR} MINOR ${FW_BINARY_MINOR})

find_package(Git QUIET)
set(FW_GIT_HASH "00000000")
if (GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} rev-parse --short=8 HEAD
        WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
        OUTPUT_VARIABLE FW_GIT_HASH_OUT OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET
        RESULT_VARIABLE FW_GIT_RESULT)
    if (FW_GIT_RESULT EQUAL 0 AND FW_GIT_HASH_OUT MATCHES "^[0-9a-f]+$")
        set(FW_GIT_HASH ${FW_GIT_HASH_OUT})
    endif()
endif()

# FlexRay -> CAN-FD forwarding boot default (either way a runtime SUBSCRIBE overrides it)
#   ON:  forward all traffic from boot (check available bandwidth before enabling)
#   OFF: forward nothing until the comma sends SUBSCRIBE
option(FORWARD_DEFAULT_ALL "Forward all FlexRay traffic to the comma from boot" OFF)
# Highest CAN-FD data rate the comma may negotiate with SET_DATA_RATE: 0 = 2M, 1 = 5M.
set(CANFD_MAX_DATA_RATE "1" CACHE STRING "Highest negotiable CAN-FD data rate code (0=2M, 1=5M)")

# no_flash means the target is to run from RAM
# pico_set_binary_type(pico_flexray no_flash)


# Generate PIO header
pico_generate_pio_header(pico_flexray 
    ${CMAKE_CURRENT_LIST_DIR}/src/flexray_bss_streamer.pio
    ${CMAKE_CURRENT_LIST_DIR}/src/flexray_forwarder_with_injector.pio
    )

# The panda interface is a vendor-specific USB device, not a CDC (serial) device,
# so stdio normally goes over UART and the USB descriptor (usb_descriptors.c) has
# only a vendor interface. When CONSOLE_OVER_USB is on, we add a second CDC
# interface to that same descriptor and route stdio through it instead, so the
# console log is reachable over the single USB port already in use for the Panda
# interface (no separate UART adapter needed). Since LIB_TINYUSB_DEVICE is
# already defined (we link tinyusb_device below), pico_stdio_usb detects that we
# own tud_init()/tud_task() ourselves and skips its own copies of both, and skips
# its own USB descriptors -- see PICO_STDIO_USB_ENABLE_TINYUSB_INIT and
# PICO_STDIO_USB_USE_DEFAULT_DESCRIPTORS in pico/stdio_usb.h.
# Set to OFF to go back to UART-only console output and a Panda-only (no CDC)
# USB descriptor, e.g. for an actual drive test where only Panda functionality
# is needed.
option(CONSOLE_OVER_USB "Print console/log output over the USB CDC interface instead of UART" ON)

if (CONSOLE_OVER_USB)
    pico_enable_stdio_usb(pico_flexray 1)
    pico_enable_stdio_uart(pico_flexray 0)
else()
    pico_enable_stdio_usb(pico_flexray 0)
    pico_enable_stdio_uart(pico_flexray 1)
endif()

# Generic live-header injection channels (flexray_fowarder_with_injector.c):
# the first INJECT_SPLICE_OFFSET_BYTES payload bytes of an injected frame are
# always left genuinely relayed from the live bus, never overridden by a
# submitted payload -- this is what gives the injector's handoff enough
# timing margin to be reliable. Larger values give more margin at the
# cost of ceding more of the payload's front to whatever the real bus is
# currently sending -- anything the host needs to control must live at or
# after this offset.
set(INJECT_SPLICE_OFFSET_BYTES "8" CACHE STRING
    "Payload byte offset (from the start of the payload) where live-header injection starts overriding content; earlier bytes are always genuinely relayed")

# Add the standard library to the build
target_link_libraries(pico_flexray
        hardware_spi
        hardware_gpio
        pico_stdlib
        tinyusb_device
        pico_multicore
        pico_flash
        pico_sha256
        pico_bootrom
        boot_picobin_headers
        boot_uf2_headers
        hardware_dma
        hardware_pio
        hardware_interp
        pico_unique_id
        )

# Add the standard include files to the build
target_include_directories(pico_flexray PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/src
)

# Enable strict compiler warnings for C sources and treat warnings as errors
target_compile_options(pico_flexray PRIVATE
        $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra -Wstrict-prototypes -Werror>
)

target_compile_definitions(pico_flexray PRIVATE
        INJECT_SPLICE_OFFSET_BYTES=${INJECT_SPLICE_OFFSET_BYTES}
        PICO_CRT0_IMAGE_TYPE_TBYB=1
        FW_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
        FW_VERSION_MINOR=${PROJECT_VERSION_MINOR}
        FW_VERSION_PATCH=${PROJECT_VERSION_PATCH}
        FW_GIT_HASH=0x${FW_GIT_HASH}u
        FORWARD_DEFAULT_ALL=$<BOOL:${FORWARD_DEFAULT_ALL}>
        CANFD_MAX_DATA_RATE=${CANFD_MAX_DATA_RATE}
        CONSOLE_OVER_USB=$<BOOL:${CONSOLE_OVER_USB}>
        $<$<BOOL:${CONSOLE_OVER_USB}>:PICO_STDIO_USB_CONNECTION_WITHOUT_DTR=1>
)

# Add any user requested libraries
target_link_libraries(pico_flexray 
        )

pico_add_extra_outputs(pico_flexray)

