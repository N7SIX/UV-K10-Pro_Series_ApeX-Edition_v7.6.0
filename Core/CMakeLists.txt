add_library(Core INTERFACE)
target_include_directories(Core INTERFACE Inc)
target_link_libraries(Core INTERFACE PY32F071_Driver)
target_compile_definitions(Core INTERFACE 
    PY32F071x8 
    USE_FULL_LL_DRIVER
)

target_sources(Core INTERFACE
    Src/main.c
    Src/py32f071_it.c
    Src/system_py32f071.c
    startup_py32f071xx.s
)

if(ENABLE_K10)
    # K10 bootloader is 8 KiB: application starts at 0x08002000 (120 KiB).
    # Generate the K10 linker script using Python for conditional multiboot overlay
    add_custom_command(
        OUTPUT "${CMAKE_BINARY_DIR}/py32f071xb_k10.ld"
        COMMAND ${CMAKE_COMMAND} -E env
            FLASH_ORIGIN="0x08002000"
            FLASH_LENGTH="120K"
            ENABLE_MULTIBOOT_OVERLAY="${ENABLE_FEAT_F4HWN_MULTIBOOT_OVERLAY}"
            ${Python3_EXECUTABLE} "${CMAKE_CURRENT_SOURCE_DIR}/gen_k10_ld.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/py32f071xb.ld.in"
            "${CMAKE_BINARY_DIR}/py32f071xb_k10.ld"
        DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/py32f071xb.ld.in"
                  "${CMAKE_CURRENT_SOURCE_DIR}/gen_k10_ld.py"
        COMMENT "Generating K10 linker script"
    )
    # Nothing else consumes the generated script, so give the build a target for it.
    add_custom_target(k10_linker_script DEPENDS "${CMAKE_BINARY_DIR}/py32f071xb_k10.ld")
    target_link_options(Core INTERFACE "-T" "${CMAKE_BINARY_DIR}/py32f071xb_k10.ld")
    # The K10 bootloader runs the PLL from HSE x3 = 48 MHz: the crystal is
    # 16 MHz, not the library default 24 MHz (which made LL compute 72 MHz and
    # every USART baud rate 1.5x too low: BLE garbled, GPS / K-port off).
    target_compile_definitions(Core INTERFACE HSE_VALUE=16000000U)
    # startup_py32f071xx.s (not preprocessed): unhandled interrupts go to the
    # HardFault handler, which still obeys the power switch on the K10.
    target_compile_options(Core INTERFACE $<$<COMPILE_LANGUAGE:ASM>:-Wa,--defsym,K10_DEFAULT_TO_HARDFAULT=1>)
else()
    target_link_options(Core INTERFACE "-T" "${CMAKE_CURRENT_SOURCE_DIR}/py32f071xb.ld")
endif()