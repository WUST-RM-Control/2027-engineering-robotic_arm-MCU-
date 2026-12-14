add_library(application OBJECT)

target_sources(application
PRIVATE
    Buzzer_Task.c
    Key_Task.c
    error_solve_Task.c
PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        freertos.h
        
)

target_link_libraries(application PUBLIC
    stm32cubemx
    common
    device
    hal
)

target_include_directories(application PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
