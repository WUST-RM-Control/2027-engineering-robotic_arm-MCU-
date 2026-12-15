add_library(application OBJECT)

target_sources(application
PRIVATE
    board_cfg/board_init.c

    sys_tasks/start_task.c
    sys_tasks/can_tx_task.c
    sys_tasks/comm_analysis_task.c
    sys_tasks/error_check_task.c
    sys_tasks/error_deal_task.c
    sys_tasks/key_led_task.c
    sys_tasks/buzzer_task.c

    user_tasks/ins_task.c
    user_tasks/remote_rx_task.c
    user_tasks/ui_task.c
    user_tasks/gimbal_task.c
    # INS.c 与 RoboControl.c 暂不编入：依赖未迁入的 Chassis.h/Gimbal.h/Shoot.h/Aim.h 等旧头文件

PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        freertos.h
        board_cfg/board_hardware.h
        board_cfg/board_init.h
        board_cfg/robot_params.h
)

target_link_libraries(application PUBLIC
    stm32cubemx
    common
    osal
    hal
    device
    srv
)

target_include_directories(application PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/board_cfg
)
