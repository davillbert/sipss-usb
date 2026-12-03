#include "sipss_fields.h"
#include "usb_protocol.h"
#include "flash_map.h"
#include "clock.h"
#ifndef FW_SLOT
#define FW_SLOT 0
#endif
#if FW_SLOT
#include "sipss_logic.h"
#endif
static uint32_t test_parameter=123;
static uint32_t sim_state;
static const struct { const char *name; uint8_t rw; } fields[] = {
    {"image",0}, {"uptime",0}, {"state",0}, {"bmi270_ok",0}, {"bmp280_ok",0}, {"test_parameter",1}, {"sim_state",0}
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
int fields_handle(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t n) {
    uint8_t r[32];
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
