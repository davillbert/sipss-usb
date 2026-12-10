#include "sipss_fields.h"
#include "usb_protocol.h"
#include "flash_map.h"
#include "clock.h"
#ifndef FW_SLOT
#define FW_SLOT 0
#endif
#if FW_SLOT
#include "sipss_logic.h"
#include "board.h"
#include "sensor_bench.h"
#include "bench_log.h"
#include "bench_uart.h"
#include "dyn_state.h"
#endif
static uint32_t test_parameter=123;
static uint32_t sim_state;
static const struct { const char *name; uint8_t rw; } fields[] = {
    {"image",0}, {"uptime",0}, {"state",0}, {"imu_ok",0}, {"baro_ok",0}, {"test_parameter",1}, {"sim_state",0}
};
static int available(unsigned i) { return i<2u || (FW_SLOT && i<sizeof fields/sizeof fields[0]); }
static uint32_t value(unsigned i) {
    switch(i) {
    case 0:return FW_SLOT;
    case 1:return millis();
#if FW_SLOT
    case 2:return sipss_state();
    case 3:return sipss_imu_ok();
    case 4:return sipss_baro_ok();
#endif
    case 5:return test_parameter;
    case 6:return sim_state;
    default:return 0;
    }
}
#if FW_SLOT
/* Extended field API (0x42/43/44) leaves the original seven u32 fields intact. */
enum { TYPE_U32=0, TYPE_BOOL=1, TYPE_F32=2 };
static const struct {const char *name;uint8_t rw,type;} extra[]={
    {"imu_temp_c",0,TYPE_F32},{"ax_g",0,TYPE_F32},{"ay_g",0,TYPE_F32},{"az_g",0,TYPE_F32},
    {"gx_dps",0,TYPE_F32},{"gy_dps",0,TYPE_F32},{"gz_dps",0,TYPE_F32},
    {"baro_temp_c",0,TYPE_F32},{"pressure_pa",0,TYPE_F32},
    {"imu_valid",0,TYPE_BOOL},{"baro_valid",0,TYPE_BOOL},
    {"imu_age_ms",0,TYPE_U32},{"baro_age_ms",0,TYPE_U32},
    {"log_rate_hz",1,TYPE_U32},{"log_active",0,TYPE_BOOL},{"log_records",0,TYPE_U32},
    {"log_size",0,TYPE_U32},{"log_capacity",0,TYPE_U32},{"log_dirty",0,TYPE_BOOL},
    {"log_layout_ok",0,TYPE_BOOL},{"log_io_error",0,TYPE_BOOL},
    {"uart_tx_enabled",1,TYPE_U32},{"uart_tx_sent",0,TYPE_U32},{"uart_tx_dropped",0,TYPE_U32},
    /* Order matches dyn_state.h readings. m5_reason bit0 = descent, bit1 = tilt. */
    {"h_rel_m",0,TYPE_F32},{"vz_down_mps",0,TYPE_F32},
    {"h_sigma_m",0,TYPE_F32},{"vz_sigma_mps",0,TYPE_F32},
    {"tilt_deg",0,TYPE_F32},{"tilt_sigma_deg",0,TYPE_F32},
    {"descent_ms",0,TYPE_U32},{"m5",0,TYPE_BOOL},{"m5_reason",0,TYPE_U32},
    /* 0 auto (condition), 1 force PC8/M5 high, 2 force it low. */
    {"m5_mode",1,TYPE_U32}
};
#define LEGACY_COUNT (sizeof fields/sizeof fields[0])
#define EXT_COUNT (LEGACY_COUNT+sizeof extra/sizeof extra[0])
static void put32(uint8_t *p,uint32_t v){for(unsigned j=0;j<4;j++)p[j]=(uint8_t)(v>>(8*j));}
static uint32_t get32(const uint8_t *p){return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);}
static int ext_value(unsigned i,uint32_t *v){
    if(i<LEGACY_COUNT){*v=value(i);return 1;}
    i-=LEGACY_COUNT;
    if(i<13)return sensor_bench_value(i,v);
    if(i>=24 && i<24u+DYN_READING_COUNT)return dyn_state_reading(i-24u,v);
    if(i==33){*v=dyn_state_mode();return 1;}
    switch(i){
    case 13:*v=sensor_bench_rate();break;
    case 14:*v=!!(bench_log_flags()&1);break;
    case 15:*v=bench_log_count();break;
    case 16:*v=bench_log_count()*LOG_RECORD_SIZE;break;
    case 17:*v=bench_log_capacity();break;
    case 18:*v=!!(bench_log_flags()&2);break;
    case 19:*v=!!(bench_log_flags()&8);break;
    case 20:*v=!!(bench_log_flags()&16);break;
    case 21:*v=bench_uart_enabled();break;
    case 22:*v=bench_uart_sent();break;
    case 23:*v=bench_uart_dropped();break;
    default:return 0;
    }
    return 1;
}
static int bench_handle(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t n){
    uint8_t r[257];uint32_t v;
    if(cmd>=0x42u&&cmd<=0x44u){
        if(n!=(cmd==0x44u?5u:1u)||p[0]>=EXT_COUNT){protocol_status(cmd,seq,1);return 1;}
        unsigned i=p[0],rw,type;const char *name;
        if(i<LEGACY_COUNT){rw=fields[i].rw;type=TYPE_U32;name=fields[i].name;}
        else {unsigned j=i-LEGACY_COUNT;rw=extra[j].rw;type=extra[j].type;name=extra[j].name;}
        if(cmd==0x42u){unsigned j=0;r[0]=0;r[1]=rw;r[2]=type;while(name[j]){r[3+j]=(uint8_t)name[j];j++;}protocol_reply(cmd,seq,r,(uint16_t)(3+j));return 1;}
        if(cmd==0x44u){
            if(!rw){protocol_status(cmd,seq,4);return 1;}
            v=get32(p+1);
            if(i==5)test_parameter=v;
            else if(i==LEGACY_COUNT+13){if(bench_log_flags()&1){protocol_status(cmd,seq,4);return 1;}if(!sensor_bench_set_rate(v)){protocol_status(cmd,seq,1);return 1;}}
            else if(i==LEGACY_COUNT+21){if(!bench_uart_set(v)){protocol_status(cmd,seq,1);return 1;}}
            else if(i==LEGACY_COUNT+33){if(!dyn_state_set_mode(v)){protocol_status(cmd,seq,1);return 1;}}
            else {protocol_status(cmd,seq,4);return 1;}
        }
        if(!ext_value(i,&v)){protocol_status(cmd,seq,7);return 1;}
        r[0]=0;put32(r+1,v);protocol_reply(cmd,seq,r,5);return 1;
    }
    if(cmd==0x45u){ /* journal info */
        if(n){protocol_status(cmd,seq,1);return 1;}
        r[0]=0;r[1]=1;r[2]=bench_log_flags();put32(r+3,bench_log_count());put32(r+7,bench_log_capacity());put32(r+11,sensor_bench_rate());
        protocol_reply(cmd,seq,r,15);return 1;
    }
    if(cmd==0x46u){ /* start / stop / confirmed erase */
        uint8_t st=1;
        if(n==1&&p[0]==0){bench_log_stop();st=0;}
        else if(n==1&&p[0]==1)st=bench_log_start();
        else if(n==5&&p[0]==2&&get32(p+1)==0x53415245u)st=bench_log_erase();
        protocol_status(cmd,seq,st);return 1;
    }
    if(cmd==0x47u){ /* read only from committed journal */
        if(n!=6){protocol_status(cmd,seq,1);return 1;}
        uint32_t off=get32(p);unsigned len=(unsigned)p[4]|((unsigned)p[5]<<8);
        if(!len||len>256||off>bench_log_count()*LOG_RECORD_SIZE||len>bench_log_count()*LOG_RECORD_SIZE-off){protocol_status(cmd,seq,1);return 1;}
        if(bench_log_flags()&1){protocol_status(cmd,seq,4);return 1;}
        if(!bench_log_read(off,r+1,len)){protocol_status(cmd,seq,6);return 1;}
        r[0]=0;protocol_reply(cmd,seq,r,(uint16_t)(1+len));return 1;
    }
    return 0;
}
#endif
int fields_handle(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t n) {
    uint8_t r[32];
#if FW_SLOT
    if(bench_handle(cmd,seq,p,n))return 1;
#endif
    /* Read-only bench measurement; no command reaches physical outputs. */
    if (cmd == 0x41u) {
#if FW_SLOT
        uint8_t sample[49];
        if (n) { protocol_status(cmd,seq,1); return 1; }
        sample[0] = 0;
        sensor_bench_snapshot(sample+1);
        protocol_reply(cmd,seq,sample,sizeof sample);
#else
        protocol_status(cmd,seq,5);
#endif
        return 1;
    }
    if(cmd==USB_CMD_SIM) {
        if(!FW_SLOT || n!=1 || p[0]>1) protocol_status(cmd,seq,1);
        else { sim_state=p[0]; protocol_status(cmd,seq,0); }
        return 1;
    }
    if(cmd!=USB_CMD_FIELD_INFO && cmd!=USB_CMD_FIELD_GET && cmd!=USB_CMD_FIELD_SET) return 0;
    if(n!=(cmd==USB_CMD_FIELD_SET?5:1) || !available(p[0])) { protocol_status(cmd,seq,1); return 1; }
    unsigned i=p[0];
    if(cmd==USB_CMD_FIELD_INFO) {
        unsigned j=0; r[0]=0; r[1]=fields[i].rw;
        while(fields[i].name[j]) { r[2+j]=fields[i].name[j]; j++; }
        protocol_reply(cmd,seq,r,(uint16_t)(2+j)); return 1;
    }
    if(cmd==USB_CMD_FIELD_SET) {
        if(i!=5) { protocol_status(cmd,seq,4); return 1; }
        test_parameter=(uint32_t)p[1]|((uint32_t)p[2]<<8)|((uint32_t)p[3]<<16)|((uint32_t)p[4]<<24);
    }
    uint32_t v=value(i); r[0]=0;
    for(unsigned j=0;j<4;j++) r[1+j]=(uint8_t)(v>>(8*j));
    protocol_reply(cmd,seq,r,5); return 1;
}
