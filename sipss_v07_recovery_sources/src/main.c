#include "board.h"
#include "sensor_bench.h"
#include "bench_log.h"
#include "bench_uart.h"
#include "sipss_logic.h"
#include "flash_map.h"
#include "flash_prog.h"
#include "usb_cdc.h"
#include "usb_protocol.h"
#include "sipss_fields.h"
#include "stm32f405_regs.h"
void protocol_handle(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t n) {
    meta_t m;
    if(fields_handle(cmd,seq,p,n)) return;
    if(cmd==USB_CMD_PING && !n) {
        flash_meta_read(&m);
        uint8_t info[]={2,(uint8_t)m.active,(uint8_t)m.fw1_valid,(uint8_t)m.fw2_valid,(uint8_t)m.stay,FW_SLOT};
        protocol_reply(cmd,seq,info,sizeof info); return;
    }
    if(cmd==USB_CMD_BOOT && !n) {
        bench_log_stop();
        flash_meta_read(&m); m.stay=1; m.active=FW_SLOT;
        if(!flash_meta_write(&m)) { protocol_status(cmd,seq,6); return; }
        protocol_status(cmd,seq,0); usb_disconnect();
        REG32(0xE000ED0CUL)=0x05FA0004UL; for(;;) {}
    }
    if(cmd==USB_CMD_RESET && !n) {
        bench_log_stop();
        protocol_status(cmd,seq,0); usb_disconnect();
        REG32(0xE000ED0CUL)=0x05FA0004UL; for(;;) {}
    }
    protocol_status(cmd,seq,5);
}
int main(void) {
    board_init();
    usb_init();
    sipss_init();
    bench_log_init();
    sensor_bench_init();
    for(;;) { protocol_poll(); sipss_poll(); sensor_bench_poll(); bench_uart_poll(); }
}
