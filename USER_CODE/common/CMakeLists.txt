add_library(common STATIC)

target_sources(common
PRIVATE
    chirp.c
    controller.c
    CRC8_CRC16.c
    FIR.c
    Inertia_scheduling.c
    kalman_filter.c
    math_utils.c
    PID.c
    QuaternionEKF.c
    quintic_traj.c
    RingBuffer.c
    Stribeck.c
    Trajectory_occurs.c

PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        chirp.h
        controller.h
        CRC8_CRC16.h
        FIR.h
        Inertia_scheduling.h
        kalman_filter.h
        math_utils.h
        PID.h
        QuaternionEKF.h
        quintic_traj.h
        RingBuffer.h
        Stribeck.h
        Trajectory_occurs.h
)

# L0 基础算法层：零板级头、零硬件定时器、零 OS 与零 hal 回链，仅依赖 CMSIS-DSP
target_link_libraries(common PUBLIC
    CMSISDSP
)

target_include_directories(common PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
