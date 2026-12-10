/* Adapter for the ST USB Device CDC class. No application commands here. */
#include "usbd_cdc_if.h"
#include "usbd_core.h"
#include <string.h>
extern USBD_HandleTypeDef hUsbDeviceFS;
static uint32_t rx_words[16];
static uint32_t tx_words[80];
static volatile uint32_t rx_count, rx_offset;
static uint8_t coding[7]={0x00,0xc2,0x01,0,0,0,8};
static int8_t init(void) {
    rx_count=rx_offset=0;
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS,(uint8_t*)tx_words,0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS,(uint8_t*)rx_words);
    return USBD_OK;
}
static int8_t deinit(void) { rx_count=rx_offset=0; return USBD_OK; }
static int8_t control(uint8_t cmd,uint8_t *p,uint16_t n) {
    if(cmd==CDC_SET_LINE_CODING && n==7) memcpy(coding,p,7);
    if(cmd==CDC_GET_LINE_CODING && n>=7) memcpy(p,coding,7);
    return USBD_OK;
}
static int8_t receive(uint8_t *p,uint32_t *n) {
    (void)p;
    if (*n && *n<=sizeof rx_words) { rx_offset=0; rx_count=*n; }
    else USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    /* Leave OUT NAKed until the main loop consumes the packet. */
    return USBD_OK;
}
static int8_t complete(uint8_t *p,uint32_t *n,uint8_t ep) { (void)p;(void)n;(void)ep;return USBD_OK; }
USBD_CDC_ItfTypeDef USBD_Interface_fops_FS={init,deinit,control,receive,complete};
uint32_t cdc_read(uint8_t *dst,uint32_t max) {
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    uint32_t n=rx_count-rx_offset; if(n>max)n=max;
    if(n) { memcpy(dst,(uint8_t*)rx_words+rx_offset,n); rx_offset+=n;
        if(rx_offset==rx_count) {rx_count=rx_offset=0; if(hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED) USBD_CDC_ReceivePacket(&hUsbDeviceFS);}
    }
    __set_PRIMASK(irq); return n;
}
uint8_t CDC_Transmit_FS(uint8_t *p,uint16_t n) {
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    uint8_t status=USBD_FAIL;
    USBD_CDC_HandleTypeDef *h=hUsbDeviceFS.pClassData;
    if(hUsbDeviceFS.dev_state==USBD_STATE_CONFIGURED && h && n<=sizeof tx_words) {
        if(h->TxState) status=USBD_BUSY;
        else {memcpy(tx_words,p,n); USBD_CDC_SetTxBuffer(&hUsbDeviceFS,(uint8_t*)tx_words,n);status=USBD_CDC_TransmitPacket(&hUsbDeviceFS);}
    }
    __set_PRIMASK(irq);return status;
}
int cdc_tx_done(void) {
    uint32_t irq=__get_PRIMASK(); __disable_irq();
    USBD_CDC_HandleTypeDef *h=hUsbDeviceFS.pClassData;
    int done=(hUsbDeviceFS.dev_state!=USBD_STATE_CONFIGURED || !h)?-1:!h->TxState;
    __set_PRIMASK(irq);return done;
}
