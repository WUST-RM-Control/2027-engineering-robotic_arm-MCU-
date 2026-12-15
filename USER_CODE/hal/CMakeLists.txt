add_library(hal STATIC)

target_sources(hal
PRIVATE
    CAN_Driver.c
    DWT.c
    USART_Driver.c
    USB_Driver.c
PUBLIC
    FILE_SET HEADERS
    BASE_DIRS ${CMAKE_CURRENT_SOURCE_DIR}
    FILES
        CAN_Driver.h
        DWT.h
        USART_Driver.h
        USB_Driver.h
)

# L2 外设封装层：仅依赖底层 HAL、L0 common（RingBuffer）与 L1 osal，严禁反向依赖 device
target_link_libraries(hal PUBLIC
    stm32cubemx
    common
    osal
)

target_include_directories(hal PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)
