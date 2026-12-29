# CMake toolchain file for the STM32U073 Cortex-M0+ target.
#
# Supply the compiler as an absolute path through -DARM_NONE_EABI_GCC=... or
# the ARM_NONE_EABI_GCC environment variable. This file deliberately does not
# contain a machine-specific toolchain path.

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR cortex-m0plus)

if(NOT DEFINED ARM_NONE_EABI_GCC OR ARM_NONE_EABI_GCC STREQUAL "")
    if(DEFINED ENV{ARM_NONE_EABI_GCC} AND NOT "$ENV{ARM_NONE_EABI_GCC}" STREQUAL "")
        set(ARM_NONE_EABI_GCC "$ENV{ARM_NONE_EABI_GCC}")
    elseif(DEFINED ENV{ARM_GCC} AND NOT "$ENV{ARM_GCC}" STREQUAL "")
        set(ARM_NONE_EABI_GCC "$ENV{ARM_GCC}")
    elseif(DEFINED CMAKE_C_COMPILER AND NOT "${CMAKE_C_COMPILER}" STREQUAL "")
        set(ARM_NONE_EABI_GCC "${CMAKE_C_COMPILER}")
    endif()
endif()

if(NOT DEFINED ARM_NONE_EABI_GCC OR ARM_NONE_EABI_GCC STREQUAL "")
    message(FATAL_ERROR
        "ARM_NONE_EABI_GCC is required. Pass an absolute path with "
        "-DARM_NONE_EABI_GCC=<path-to-arm-none-eabi-gcc[.exe]> or set the "
        "ARM_NONE_EABI_GCC environment variable.")
endif()

get_filename_component(_arm_gcc "${ARM_NONE_EABI_GCC}" ABSOLUTE)
if(NOT EXISTS "${_arm_gcc}")
    message(FATAL_ERROR
        "ARM compiler does not exist: ${_arm_gcc}")
endif()

get_filename_component(_arm_gcc_name "${_arm_gcc}" NAME)
if(NOT _arm_gcc_name MATCHES "^arm-none-eabi-gcc(-.*)?(\\.exe)?$")
    message(FATAL_ERROR
        "ARM_NONE_EABI_GCC must name arm-none-eabi-gcc or a versioned "
        "arm-none-eabi-gcc executable, got: ${_arm_gcc}")
endif()

get_filename_component(_arm_bin_dir "${_arm_gcc}" DIRECTORY)

function(_find_arm_sibling output_name tool_name)
    foreach(_candidate
            "${_arm_bin_dir}/${tool_name}"
            "${_arm_bin_dir}/${tool_name}.exe")
        if(EXISTS "${_candidate}")
            set(${output_name} "${_candidate}" PARENT_SCOPE)
            return()
        endif()
    endforeach()
    message(FATAL_ERROR
        "ARM toolchain sibling is missing beside ${_arm_gcc}: "
        "${tool_name}[.exe]")
endfunction()

_find_arm_sibling(_arm_gxx arm-none-eabi-g++)
_find_arm_sibling(_arm_ar arm-none-eabi-ar)
_find_arm_sibling(_arm_ranlib arm-none-eabi-ranlib)
_find_arm_sibling(_arm_objcopy arm-none-eabi-objcopy)
_find_arm_sibling(_arm_size arm-none-eabi-size)

set(ARM_NONE_EABI_GCC "${_arm_gcc}" CACHE FILEPATH
    "Absolute path to arm-none-eabi-gcc" FORCE)
set(ARM_NONE_EABI_GXX "${_arm_gxx}" CACHE FILEPATH
    "Absolute path to arm-none-eabi-g++" FORCE)
set(ARM_NONE_EABI_OBJCOPY "${_arm_objcopy}" CACHE FILEPATH
    "Absolute path to arm-none-eabi-objcopy" FORCE)
set(ARM_NONE_EABI_SIZE "${_arm_size}" CACHE FILEPATH
    "Absolute path to arm-none-eabi-size" FORCE)

set(CMAKE_C_COMPILER "${_arm_gcc}" CACHE FILEPATH
    "C compiler" FORCE)
set(CMAKE_CXX_COMPILER "${_arm_gxx}" CACHE FILEPATH
    "C++ compiler" FORCE)
set(CMAKE_ASM_COMPILER "${_arm_gcc}" CACHE FILEPATH
    "Assembler driver" FORCE)
set(CMAKE_AR "${_arm_ar}" CACHE FILEPATH
    "Archiver" FORCE)
set(CMAKE_RANLIB "${_arm_ranlib}" CACHE FILEPATH
    "Ranlib" FORCE)
set(CMAKE_OBJCOPY "${_arm_objcopy}" CACHE FILEPATH
    "Binary conversion tool" FORCE)
set(CMAKE_SIZE "${_arm_size}" CACHE FILEPATH
    "Image size tool" FORCE)

# Configure-time compiler checks must not attempt to link a host executable.
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_TRY_COMPILE_PLATFORM_VARIABLES
    ARM_NONE_EABI_GCC
    ARM_NONE_EABI_GXX
    ARM_NONE_EABI_OBJCOPY
    ARM_NONE_EABI_SIZE
)

set(_arm_cpu_flags
    "-mcpu=cortex-m0plus"
    "-mthumb"
)
string(JOIN " " _arm_cpu_flags_string ${_arm_cpu_flags})
set(CMAKE_C_FLAGS_INIT
    "${_arm_cpu_flags_string} -ffunction-sections -fdata-sections")
set(CMAKE_CXX_FLAGS_INIT
    "${_arm_cpu_flags_string} -ffunction-sections -fdata-sections")
set(CMAKE_ASM_FLAGS_INIT "${_arm_cpu_flags_string}")
