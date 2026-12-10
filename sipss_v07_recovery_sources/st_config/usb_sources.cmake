set(HAL_DIR ${CMAKE_CURRENT_LIST_DIR}/../Drivers/STM32F4xx_HAL_Driver)
set(USB_DIR ${CMAKE_CURRENT_LIST_DIR}/../Middlewares/ST/STM32_USB_Device_Library)
set(ST_INCLUDES st_config USB_DEVICE/App USB_DEVICE/Target
    ${HAL_DIR}/Inc ${HAL_DIR}/Inc/Legacy
    Drivers/CMSIS/Include Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${USB_DIR}/Core/Inc ${USB_DIR}/Class/CDC/Inc)
set(ST_SOURCES st_config/system_stm32f4xx.c
    USB_DEVICE/App/usb_device.c USB_DEVICE/App/usbd_cdc_if.c USB_DEVICE/App/usbd_desc.c
    USB_DEVICE/Target/usbd_conf.c
    ${USB_DIR}/Core/Src/usbd_core.c ${USB_DIR}/Core/Src/usbd_ctlreq.c ${USB_DIR}/Core/Src/usbd_ioreq.c
    ${USB_DIR}/Class/CDC/Src/usbd_cdc.c)
foreach(part hal hal_cortex hal_gpio hal_rcc hal_rcc_ex hal_pwr hal_pwr_ex hal_pcd hal_pcd_ex ll_usb)
    list(APPEND ST_SOURCES ${HAL_DIR}/Src/stm32f4xx_${part}.c)
endforeach()
