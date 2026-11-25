# Finds an arm-none-eabi GCC that runs on this machine. Override with
# -DARM_GCC_DIR=<directory with arm-none-eabi-gcc> or the environment variable.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m0plus)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ARM_GCC_DIR)

if(NOT ARM_GCC_DIR)
  set(ARM_GCC_DIR "$ENV{ARM_GCC_DIR}")
endif()
if(NOT ARM_GCC_DIR)
  set(home "$ENV{HOME}")
  file(GLOB candidates
    "${home}/Library/Application Support/stm32cube/bundles/gnu-tools-for-stm32/*/bin"
    "${home}/.local/share/stm32cube/bundles/gnu-tools-for-stm32/*/bin"
    "/Applications/ArmGNUToolchain/*/arm-none-eabi/bin")
  list(SORT candidates COMPARE NATURAL ORDER DESCENDING)
  string(REPLACE ":" ";" path "$ENV{PATH}")
  foreach(dir IN LISTS candidates path)
    if(EXISTS "${dir}/arm-none-eabi-gcc")
      # One for another CPU type does not start.
      execute_process(COMMAND "${dir}/arm-none-eabi-gcc" --version
        RESULT_VARIABLE status OUTPUT_QUIET ERROR_QUIET)
      if(status EQUAL 0)
        set(ARM_GCC_DIR "${dir}")
        break()
      endif()
    endif()
  endforeach()
endif()
if(NOT ARM_GCC_DIR)
  message(FATAL_ERROR "No working arm-none-eabi-gcc found; set ARM_GCC_DIR")
endif()
set(ARM_GCC_DIR "${ARM_GCC_DIR}" CACHE PATH "arm-none-eabi-gcc directory")

set(CMAKE_C_COMPILER "${ARM_GCC_DIR}/arm-none-eabi-gcc")
set(CMAKE_CXX_COMPILER "${ARM_GCC_DIR}/arm-none-eabi-g++")
set(CMAKE_ASM_COMPILER "${ARM_GCC_DIR}/arm-none-eabi-gcc")
set(CMAKE_OBJCOPY "${ARM_GCC_DIR}/arm-none-eabi-objcopy")
set(CMAKE_SIZE "${ARM_GCC_DIR}/arm-none-eabi-size")

set(cpu "-mcpu=cortex-m0plus -mthumb -ffunction-sections -fdata-sections")
set(CMAKE_C_FLAGS_INIT "${cpu}")
set(CMAKE_CXX_FLAGS_INIT "${cpu} -fno-exceptions -fno-rtti -fno-threadsafe-statics -fno-use-cxa-atexit")
set(CMAKE_ASM_FLAGS_INIT "${cpu}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${cpu} --specs=nano.specs -nostartfiles -Wl,--gc-sections")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
