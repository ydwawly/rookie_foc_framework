#此文件从模板自动生成! 请勿更改!
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
cmake_minimum_required(VERSION 3.22)

# specify cross-compilers and tools
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER  arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# project settings
project(rookie_foc_framework C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

# Hardware floating point
add_compile_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)
add_link_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)

add_compile_options(-mcpu=cortex-m4 -mthumb -mthumb-interwork)
add_compile_options(-ffunction-sections -fdata-sections -fno-common -fmessage-length=0)

# Enable assembler files preprocessing
add_compile_options($<$<COMPILE_LANGUAGE:ASM>:-x$<SEMICOLON>assembler-with-cpp>)

if ("${CMAKE_BUILD_TYPE}" STREQUAL "Release"
        OR "${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")

    add_compile_options(-O2 -g -fno-math-errno -flto)
    add_link_options(-flto)

elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")

    add_compile_options(-Os -fno-math-errno)

else ()

    add_compile_options(-Og -g)

endif ()

include_directories(
        Core/Inc
        Drivers/STM32G4xx_HAL_Driver/Inc
        Drivers/STM32G4xx_HAL_Driver/Inc/Legacy
        Drivers/CMSIS/Device/ST/STM32G4xx/Include
        Drivers/CMSIS/Include
        BSP
        App
        FOC_Core
        Addons/Debug
        Addons/Comp
        Addons/Calib
        Addons/Sensorless
)

add_definitions(-DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx)

# CubeMX 自动生成的源文件
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS "Core/*.c" "Core/*.s" "Drivers/*.c" "Drivers/*.s")
set(LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/STM32G431RBTX_FLASH.ld)

add_link_options(-Wl,-gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map)
add_link_options(-mcpu=cortex-m4 -mthumb -mthumb-interwork)
add_link_options(-T ${LINKER_SCRIPT})
add_link_options(-Wl,--no-warn-rwx-segments)
add_executable(${PROJECT_NAME}.elf ${SOURCES} ${LINKER_SCRIPT})

# ==================== User Sources ====================
target_sources(${PROJECT_NAME}.elf PRIVATE
        # BSP（硬件黑盒层）
        BSP/bsp_adc.c
        BSP/bsp_encoder.c
        BSP/bsp_pwm.c

        # FOC Core（经典 FOC 核心层）
        FOC_Core/foc_math.c
        FOC_Core/motor.c
        FOC_Core/pid.c
        FOC_Core/protect.c

        # Addons/Debug（上位机调试）
        Addons/Debug/debug_vofa.c

        # Addons/Comp（高阶控制与补偿插件）
        Addons/Comp/ladrc.c
        Addons/Comp/ctrl_current.c
        Addons/Comp/comp_deadtime.c
        Addons/Comp/comp_motor.c

        # Addons/Calib（参数辨识与校准插件）
        Addons/Calib/motor_calib.c
        Addons/Calib/calib_zero.c
        Addons/Calib/identify_rl.c
        Addons/Calib/identify_flux.c

        # Addons/Sensorless（无感观测与启动插件）
        Addons/Sensorless/obs_sensorless.c
        Addons/Sensorless/obs_flux.c
        Addons/Sensorless/obs_smo.c
        Addons/Sensorless/sensorless_ctrl.c
)

set(HEX_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex)
set(BIN_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${HEX_FILE}
        COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${BIN_FILE}
        COMMENT "Building ${HEX_FILE}\nBuilding ${BIN_FILE}")