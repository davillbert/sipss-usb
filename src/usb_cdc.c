#include "usb_cdc.h"
#include "clock.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include "stm32f4xx_hal.h"
extern USBD_HandleTypeDef hUsbDeviceFS;
extern PCD_HandleTypeDef hpcd_USB_OTG_FS;
extern uint32_t cdc_read(uint8_t*,uint32_t);
extern int cdc_tx_done(void);
void OTG_FS_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS); }
void usb_init(void) { MX_USB_DEVICE_Init(); }
void usb_poll(void) { /* Interrupt-driven transport. */ }
uint32_t usb_read(uint8_t *p,uint32_t n) { return cdc_read(p,n); }
uint32_t usb_write(const uint8_t *p,uint32_t n) {
    if(n>320) return 0;
    uint32_t t=millis(); uint8_t s;
    do { s=CDC_Transmit_FS((uint8_t*)p,(uint16_t)n); if(s==USBD_FAIL) return 0; } while(s==USBD_BUSY && millis()-t<500u);
    if(s!=USBD_OK) return 0;
    int done; do { done=cdc_tx_done(); if(done<0)return 0; } while(!done && millis()-t<500u);
    return done==1?n:0;
}
void usb_disconnect(void) {
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    USBD_DeInit(&hUsbDeviceFS);
    HAL_NVIC_ClearPendingIRQ(OTG_FS_IRQn);
    uint32_t t=millis();
    while(millis()-t<300u) {}
}
