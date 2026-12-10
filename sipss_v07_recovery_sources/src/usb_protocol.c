#include "usb_protocol.h"
#include "usb_cdc.h"
#include "clock.h"
static uint8_t frame[4+PROTO_MAX+2];
static unsigned got, need;
static uint32_t last;
static uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t c=0xffff;
    while(n--) { c ^= (uint16_t)*p++ << 8; for(unsigned j=0;j<8;j++) c=(uint16_t)((c<<1)^((c&0x8000)?0x1021:0)); }
    return c;
}
void protocol_reply(uint8_t cmd,uint8_t seq,const uint8_t *p,uint16_t n) {
    uint8_t b[7+PROTO_MAX];
    if(n>PROTO_MAX) return;
    b[0]=0xa5; b[1]=cmd; b[2]=seq; b[3]=n; b[4]=n>>8;
    for(unsigned i=0;i<n;i++) b[5+i]=p[i];
    uint16_t c=crc16(b+1,4+n); b[5+n]=c; b[6+n]=c>>8;
    usb_write(b,7+n);
}
void protocol_status(uint8_t cmd,uint8_t seq,uint8_t s) { protocol_reply(cmd,seq,&s,1); }
void protocol_poll(void) {
    uint8_t chunk[64];
    usb_poll();
    if(got && millis()-last>500u) got=need=0;
    unsigned n=usb_read(chunk,sizeof chunk);
    for(unsigned i=0;i<n;i++) {
        uint8_t b=chunk[i]; last=millis();
        if(!got) { if(b==0xa5) got=1; continue; }
        frame[got++-1]=b;
        if(got==5) {
            unsigned len=frame[2]|((unsigned)frame[3]<<8);
            if(len>PROTO_MAX) { got=need=0; continue; }
            need=7+len;
        }
        if(need && got==need) {
            unsigned body=need-3;
            got=need=0;
            if(crc16(frame,body)==(uint16_t)(frame[body]|((uint16_t)frame[body+1]<<8)))
                protocol_handle(frame[0],frame[1],frame+4,(uint16_t)(body-4));
        }
    }
}
