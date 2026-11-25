enable_language(ASM)

FetchContent_Declare(cmsis_core
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-core
  GIT_TAG v5.9.0_20250520 GIT_SHALLOW ON SOURCE_SUBDIR none)
FetchContent_Declare(cmsis_device
  GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-device-g0
  GIT_TAG v1.4.4 GIT_SHALLOW ON SOURCE_SUBDIR none)
FetchContent_Declare(tinyusb
  GIT_REPOSITORY https://github.com/hathach/tinyusb
  GIT_TAG 0.20.0 GIT_SHALLOW ON GIT_SUBMODULES "" SOURCE_SUBDIR none)
FetchContent_MakeAvailable(cmsis_core cmsis_device tinyusb)

add_executable(fixtureaction
  main.cc stm32_hal.cc clock.cc uart.cc usb_descriptors.c syscalls.c
  ${cmsis_device_SOURCE_DIR}/Source/Templates/gcc/startup_stm32g0b1xx.s
  ${cmsis_device_SOURCE_DIR}/Source/Templates/system_stm32g0xx.c
  ${tinyusb_SOURCE_DIR}/src/tusb.c
  ${tinyusb_SOURCE_DIR}/src/common/tusb_fifo.c
  ${tinyusb_SOURCE_DIR}/src/device/usbd.c
  ${tinyusb_SOURCE_DIR}/src/device/usbd_control.c
  ${tinyusb_SOURCE_DIR}/src/class/cdc/cdc_device.c
  ${tinyusb_SOURCE_DIR}/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c)
set_target_properties(fixtureaction PROPERTIES SUFFIX .elf)
target_include_directories(fixtureaction PRIVATE . ${tinyusb_SOURCE_DIR}/src
  ${cmsis_device_SOURCE_DIR}/Include)
# CMSIS core ships under Include or CMSIS/Core/Include, depending on the tag.
find_path(CMSIS_CORE_INCLUDE core_cm0plus.h REQUIRED NO_DEFAULT_PATH NO_CMAKE_FIND_ROOT_PATH
  PATHS ${cmsis_core_SOURCE_DIR}/Include ${cmsis_core_SOURCE_DIR}/Core/Include
        ${cmsis_core_SOURCE_DIR}/CMSIS/Core/Include)
target_include_directories(fixtureaction SYSTEM PRIVATE ${CMSIS_CORE_INCLUDE})
target_compile_definitions(fixtureaction PRIVATE STM32G0B1xx CFG_TUSB_MCU=OPT_MCU_STM32G0)
set_source_files_properties(main.cc stm32_hal.cc clock.cc uart.cc usb_descriptors.c PROPERTIES
  COMPILE_OPTIONS "-Wall;-Wextra")
target_link_libraries(fixtureaction PRIVATE fixa_core)
set(LD ${CMAKE_CURRENT_SOURCE_DIR}/stm32g0b1re.ld)
target_link_options(fixtureaction PRIVATE -T${LD} -Wl,-Map=fixtureaction.map)
set_target_properties(fixtureaction PROPERTIES LINK_DEPENDS ${LD})
add_custom_command(TARGET fixtureaction POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:fixtureaction> fixtureaction.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:fixtureaction> fixtureaction.hex
  COMMAND ${CMAKE_SIZE} $<TARGET_FILE:fixtureaction>)
