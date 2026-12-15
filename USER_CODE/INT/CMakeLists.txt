# OBJECT：HAL weak 回调必须作为 .obj 直接参与链接，
# 放进 STATIC 库时 --gc-sections / 已有 weak 定义会导致覆盖失败。
add_library(INT OBJECT)

target_sources(INT
PRIVATE
    can_callback.c
    uart_callback.c
PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES

)

# L3 中断转发层：仅依赖底层 HAL 与 L2 hal，禁止包含 device 或 application 头文件
target_link_libraries(INT PUBLIC
    stm32cubemx
    hal
)

target_include_directories(INT PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
