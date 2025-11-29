cmake_minimum_required(VERSION 3.12)
set(OUTPUT_NAME sub_mros_plus_pub1)
#set(OUTPUT_NAME micro_ros_motor1)
#set(OUTPUT_NAME pub_fr_mros)
#set(OUTPUT_NAME sub_mros)
#set(OUTPUT_NAME pico_micro_ros_example)
#set(OUTPUT_NAME micro_ros_motor1)
#set(OUTPUT_NAME  mros_pusub_motor)
set(OUTPUT_NAME  mros_pusub_motor2)

include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)


include($ENV{PIMORONI_PICO_PATH}/pico_sdk_import.cmake)
include($ENV{PIMORONI_PICO_PATH}/pimoroni_pico_import.cmake)


project(${OUTPUT_NAME} C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

pico_sdk_init()
pico_find_compiler(PICO_COMPILER_LD ${PICO_GCC_TRIPLE}-ld)

link_directories(libmicroros)

add_executable(${OUTPUT_NAME}
  #  pico_micro_ros_example.cpp
 #   motor_micro_ros.cpp
  #  pub_fr_mros.cpp
  #sub_mros_plus_pub1.cpp
  #  sub_mros.cpp
  #micro_ros_motor1.cpp
  mros_pusub_motor2.cpp 
    pico_uart_transport.cpp
)

#target_link_libraries(pico_micro_ros_example
target_link_libraries(${OUTPUT_NAME}
    pico_stdlib
    microros
    pimoroni_i2c
    pico_explorer # <-- List libraries here!
    motor2040
    button
    pid
)

target_include_directories(${OUTPUT_NAME} PUBLIC
    libmicroros/include
    pico_uart_transport # Include headers specific to Pico UART transport
)

# more pim stuff
include(common/pimoroni_i2c)
include(common/pimoroni_bus)
include(libraries/bitmap_fonts/bitmap_fonts)
include(libraries/hershey_fonts/hershey_fonts)
include(libraries/pico_explorer/pico_explorer)
include(libraries/motor2040/motor2040)
include(drivers/button/button)
include(drivers/pid/pid)

SET(CMAKE_C_FLAGS  "${CMAKE_C_FLAGS} -ffunction-sections -fdata-sections")
SET(CMAKE_CXX_FLAGS  "${CMAKE_CXX_FLAGS} -ffunction-sections -fdata-sections" )

# Configure Pico
pico_enable_stdio_usb(${OUTPUT_NAME} 1)
pico_enable_stdio_uart(${OUTPUT_NAME}  0)
add_compile_definitions(PICO_UART_ENABLE_CRLF_SUPPORT=0)
add_compile_definitions(PICO_STDIO_ENABLE_CRLF_SUPPORT=0)
add_compile_definitions(PICO_STDIO_DEFAULT_CRLF=0)

# Generate UF2
pico_add_extra_outputs(${OUTPUT_NAME})
