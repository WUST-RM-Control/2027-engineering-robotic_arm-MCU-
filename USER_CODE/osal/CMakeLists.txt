add_library(osal STATIC)

target_sources(osal
PRIVATE
    osal_freertos.c
PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        osal.h
)

# 仅在 osal_freertos.c 内部接触 FreeRTOS / STM32 头文件，避免向公用接口泄漏
target_link_libraries(osal PRIVATE
    stm32cubemx
)

target_include_directories(osal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
