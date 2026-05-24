cmake_minimum_required(VERSION 3.13)

set(target_name host_audio)
add_executable(${target_name})

target_sources(${target_name} PRIVATE
 host_audio.c
 aprs_decoder.c
 usb_descriptors.c
 # include pio_usb hcd from tinyusb
 ${PICO_TINYUSB_PATH}/src/portable/raspberrypi/pio_usb/hcd_pio_usb.c
 )

target_compile_definitions(${target_name} PRIVATE 
    PIO_USB_USE_TINYUSB
)
target_include_directories(${target_name} PRIVATE ${CMAKE_CURRENT_LIST_DIR})
set_source_files_properties(aprs_decoder.c PROPERTIES COMPILE_OPTIONS "-O3;-ffast-math")

target_link_libraries(${target_name} PRIVATE 
    pico_stdlib 
    pico_pio_usb 
    tinyusb_host
    tinyusb_device
    hardware_clocks
    hardware_vreg
    m
    )

# Disable pico_enable_stdio_usb to avoid SDK warnings/conflicts.
pico_enable_stdio_usb(${target_name} 0)
pico_enable_stdio_uart(${target_name} 1)

pico_add_extra_outputs(${target_name})
