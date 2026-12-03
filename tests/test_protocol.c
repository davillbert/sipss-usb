#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "usb_protocol.h"
static uint8_t input[300], output[300], payload[260];
static unsigned pos,len,outlen,calls;
static uint32_t now;
uint32_t millis(void){return now;}
void usb_poll(void){}
uint32_t usb_read(uint8_t *p,uint32_t max){unsigned n=len-pos;if(n>max)n=max;memcpy(p,input+pos,n);pos+=n;return n;}
uint32_t usb_write(const uint8_t *p,uint32_t n){memcpy(output,p,n);outlen=n;return n;}
void protocol_handle(uint8_t c,uint8_t s,const uint8_t *p,uint16_t n){assert(c==0x11 && s==3 && n==260 && !memcmp(p,payload,n));calls++;}
int main(void){for(unsigned i=0;i<260;i++)payload[i]=(uint8_t)i;protocol_reply(0x11,3,payload,260);assert(outlen==267);memcpy(input,output,outlen);len=outlen;while(pos<len)protocol_poll();assert(calls==1);input[266]^=1;pos=0;while(pos<len)protocol_poll();assert(calls==1);input[266]^=1;pos=0;while(pos<len)protocol_poll();assert(calls==2);return 0;}
