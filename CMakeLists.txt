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
set(PICO_BOARD pico_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(MessageBoard C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

#add_compile_definitions(PICO_USE_FASTEST_SUPPORTED_CLOCK=1)
add_compile_definitions(SYS_CLK_MHZ=200)
add_executable(MessageBoard main.cpp server.cpp hx8357d.cpp )

pico_generate_pio_header(MessageBoard
    ${CMAKE_CURRENT_LIST_DIR}/hx_bus.pio
)

pico_set_program_name(MessageBoard "MessageBoard")
pico_set_program_version(MessageBoard "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(MessageBoard 1)
pico_enable_stdio_usb(MessageBoard 0)

# Add the standard library to the build
target_link_libraries(MessageBoard
        pico_stdlib)

# Add the standard include files to the build
target_include_directories(MessageBoard PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

# Add any user requested libraries
target_link_libraries(MessageBoard
        pico_cyw43_arch_lwip_threadsafe_background
        hardware_i2c
        pico_multicore
        hardware_pwm
        )

pico_add_extra_outputs(MessageBoard)

target_compile_definitions(MessageBoard PRIVATE
    #CYW43_HOST_NAME="Carrots"
)