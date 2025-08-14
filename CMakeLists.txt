cmake_minimum_required(VERSION 3.10)
project(aprf-driver)

add_library(aprf
        aprf-driver/aprf.c
)

find_path(LINUX_KERNEL_INCLUDE_DIR
    NAMES generated/uapi/linux/version.h
    PATHS /usr/src/linux-headers-${CMAKE_SYSTEM_VERSION}/include
    NO_DEFAULT_PATH
)

if(NOT LINUX_KERNEL_INCLUDE_DIR)
    message(FATAL_ERROR "Не удалось найти заголовочные файлы ядра Linux")
endif()

target_include_directories(aprf PRIVATE ${LINUX_KERNEL_INCLUDE_DIR})
