# ==============================================================================
# FOC_Lib: 2804 无刷电机三环 FOC 底层驱动静态库 (target: foc_driver)
# ==============================================================================
add_library(foc_driver STATIC
    # 顶层统一门面驱动
    src/foc_motor.c

    # 板级硬件抽象层 (BSP)
    src/bsp/bsp_led.c
    src/bsp/bsp_vbus.c
    src/bsp/foc_pwm.c
    src/bsp/foc_current.c
    src/bsp/mt6701.c

    # 核心 FOC 算法与三环控制层 (Algo)
    src/algo/foc_math.c
    src/algo/foc_core.c
    src/algo/foc_current_loop.c
    src/algo/foc_vel_loop.c
    src/algo/foc_pos_loop.c

    # 片内高速诊断示波器 (Diag)
    src/diag/foc_scope.c
)

# 对外暴露 include/ (上层仅需 #include "foc_motor.h")
target_include_directories(foc_driver
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include/bsp
        ${CMAKE_CURRENT_SOURCE_DIR}/include/algo
        ${CMAKE_CURRENT_SOURCE_DIR}/include/diag
)

target_link_libraries(foc_driver
    PUBLIC
        stm32cubemx
        m
)
