cmake_minimum_required(VERSION 3.22.0)

include(${SdkRootDirPath}/cmake/extension/mcux.cmake)

project(shared_ddr_test LANGUAGES C CXX ASM
    PROJECT_BOARD_PORT_PATH ${board_root}/${board}/demo_apps/hello_world)

include(${SdkRootDirPath}/CMakeLists.txt)

include(${CMAKE_CURRENT_LIST_DIR}/../../config.cmake)

# Secure Cortex-M33 configuration for reserved DDR access
include(${SdkRootDirPath}/${board_root}/${board}/trustzone_examples/reconfig.cmake OPTIONAL)

mcux_add_armgcc_linker_script(
    TARGETS debug release
    BASE_PATH ${SdkRootDirPath}
    LINKER ${device_root}/${soc_portfolio}/${soc_series}/${device}/gcc/${CONFIG_MCUX_TOOLCHAIN_LINKER_DEVICE_PREFIX}_ram_s.ld
)

mcux_add_source(
    SOURCES
        main_updates_included_till_18Dec26.c
        hardware_init.c
        rsc_table.c
)

mcux_add_include(
    BASE_PATH ${SdkRootDirPath}
    INCLUDES middleware/multicore/remoteproc

)

mcux_add_configuration(
    CC
      "-D__USE_SHMEM"
      "-DPRINTF_ADVANCED_ENABLE=1"
)

mcux_add_linker_symbol(SYMBOLS "__stack_size__=0x400")
mcux_add_linker_symbol(SYMBOLS "__heap_size__=0x2000")
mcux_add_linker_symbol(SYMBOLS "__use_shmem__=1")
mcux_add_linker_symbol(SYMBOLS "__multicore__=1")

mcux_convert_binary(
    BINARY ${APPLICATION_BINARY_DIR}/${MCUX_SDK_PROJECT_NAME}.bin
)
