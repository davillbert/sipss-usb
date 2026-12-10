#include <assert.h>
#include <string.h>
#include <stdint.h>
#include "sipss_fields.h"
#include "sipss_logic.h"
#include "sensor_bench.h"
#include "bench_log.h"
#include "usb_protocol.h"
static uint32_t uart_enabled;
int bench_uart_set(uint32_t e){if(e>1)return 0;uart_enabled=e;return 1;}
uint32_t bench_uart_enabled(void){return uart_enabled;}
uint32_t bench_uart_sent(void){return 42;}
uint32_t bench_uart_dropped(void){return 3;}
static uint8_t response[260];static uint16_t len;static uint32_t rate=10;static uint8_t flags=8;
void protocol_reply(uint8_t c,uint8_t s,const uint8_t *p,uint16_t n){(void)c;(void)s;len=n;memcpy(response,p,n);}
void protocol_status(uint8_t c,uint8_t s,uint8_t status){protocol_reply(c,s,&status,1);}
uint32_t millis(void){return 123;}
sipss_state_t sipss_state(void){return SIPSS_READY;}
int sipss_imu_ok(void){return 1;}int sipss_baro_ok(void){return 1;}
void sensor_bench_snapshot(uint8_t out[48]){memset(out,0,48);out[0]=1;}
int sensor_bench_value(unsigned i,uint32_t *b){if(i==1){*b=0x3f800000;return 1;}return 0;}
uint32_t sensor_bench_rate(void){return rate;}
int sensor_bench_set_rate(uint32_t hz){if(hz<1||hz>20)return 0;rate=hz;return 1;}
uint8_t bench_log_flags(void){return flags;}
uint32_t bench_log_count(void){return 1;}
uint32_t bench_log_capacity(void){return 4096;}
void bench_log_stop(void){flags&=~1;}
uint8_t bench_log_start(void){return 7;}
uint8_t bench_log_erase(void){return 0;}
int bench_log_read(uint32_t o,uint8_t *out,uint32_t n){if(o||n!=64)return 0;memset(out,0,n);return 1;}
int main(void){
    uint8_t b[6]={0};assert(fields_handle(0x32,1,b,1)&&len==7&&response[0]==0);
    b[0]=8;assert(fields_handle(0x42,1,b,1)&&response[2]==2&&!memcmp(response+3,"ax_g",4));
    assert(fields_handle(0x43,1,b,1)&&len==5&&response[3]==0x80&&response[4]==0x3f);
    b[0]=7;assert(fields_handle(0x43,1,b,1)&&len==1&&response[0]==7);
    b[0]=8;assert(fields_handle(0x44,1,b,5)&&response[0]==4);
    b[0]=20;b[1]=20;assert(fields_handle(0x44,1,b,5)&&response[0]==0&&rate==20);
    b[1]=21;assert(fields_handle(0x44,1,b,5)&&response[0]==1&&rate==20);
    flags|=1;b[1]=10;assert(fields_handle(0x44,1,b,5)&&response[0]==4);flags&=~1;
    assert(fields_handle(0x45,1,b,0)&&len==15&&response[1]==1);
    memset(b,0,sizeof b);b[4]=64;assert(fields_handle(0x47,1,b,6)&&len==65&&response[0]==0);
    b[4]=65;assert(fields_handle(0x47,1,b,6)&&len==1&&response[0]==1);
    memset(b,0,sizeof b);b[0]=28;assert(fields_handle(0x43,1,b,1)&&response[1]==0);
    b[1]=1;assert(fields_handle(0x44,1,b,5)&&response[0]==0&&uart_enabled==1);
    b[1]=2;assert(fields_handle(0x44,1,b,5)&&response[0]==1&&uart_enabled==1);
    b[1]=0;assert(fields_handle(0x44,1,b,5)&&response[0]==0&&uart_enabled==0);
    b[0]=29;assert(fields_handle(0x43,1,b,1)&&response[1]==42);
    b[0]=30;assert(fields_handle(0x43,1,b,1)&&response[1]==3);
    return 0;
}
