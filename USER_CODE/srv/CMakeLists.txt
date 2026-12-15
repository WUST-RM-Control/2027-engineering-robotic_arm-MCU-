option(ENABLE_BENCH_TESTS "Compile srv/bench bench test modules (chirp_pid_test, rnea_test)" ON)

add_library(srv STATIC)

target_sources(srv
PRIVATE
    control/joint_calc.c

    motion/pbd_player.c
    motion/pbd_teach.c
    motion/pbd_traj_data.c

    diag/joint_diag_log.c
    # diag/Vofa.c 暂排除在构建外：仍引用旧工程 Shoot_Fric_* 全局变量

PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        control/joint_calc.h

        motion/pbd_player.h
        motion/pbd_teach.h
        motion/pbd_traj_data.h
        motion/static_poses_waypoints.h

        diag/joint_diag_log.h
        diag/joint_diag_channels.def
)

if(ENABLE_BENCH_TESTS)
    target_sources(srv
    PRIVATE
        bench/chirp_pid_test.c
        bench/rnea_test.c

    PUBLIC
        FILE_SET HEADERS
        BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
        FILES
            bench/chirp_pid_test.h
            bench/rnea_test.h
    )
endif()

# L5 业务服务层：依赖 common (L0) 与 device (L4)；diag/bench 通过输出回调解耦 USB_Driver.h
target_link_libraries(srv PUBLIC
    stm32cubemx
    common
    device
)

target_include_directories(srv PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/control
    ${CMAKE_CURRENT_SOURCE_DIR}/motion
    ${CMAKE_CURRENT_SOURCE_DIR}/diag
    ${CMAKE_CURRENT_SOURCE_DIR}/bench
)
