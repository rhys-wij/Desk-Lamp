cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(mic_capture C CXX ASM)
pico_sdk_init()

# Git hash baked into INFO / frame metadata (-dirty if uncommitted changes)
execute_process(
    COMMAND git describe --always --dirty --abbrev=10
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    OUTPUT_VARIABLE GIT_HASH
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)
if(NOT GIT_HASH)
    set(GIT_HASH "nogit")
endif()

# 0 = rising, 1 = falling, 2 = both (see src/config.h)
set(PDM_SAMPLE_EDGE 1 CACHE STRING "PDM sample edge")

add_executable(mic_capture src/main.c)
pico_generate_pio_header(mic_capture ${CMAKE_CURRENT_LIST_DIR}/pio/pdm_capture.pio)

target_include_directories(mic_capture PRIVATE src)
target_compile_definitions(mic_capture PRIVATE
    GIT_HASH="${GIT_HASH}"
    PICO_STDIO_DEFAULT_CRLF=0
    PDM_SAMPLE_EDGE=${PDM_SAMPLE_EDGE}
)
target_link_libraries(mic_capture pico_stdlib hardware_pio hardware_pwm hardware_clocks hardware_dma)

# GP0/GP1 are mic data, so no UART stdio
pico_enable_stdio_usb(mic_capture 1)
pico_enable_stdio_uart(mic_capture 0)

pico_add_extra_outputs(mic_capture)
