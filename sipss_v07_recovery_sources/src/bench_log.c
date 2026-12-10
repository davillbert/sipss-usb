#include "bench_log.h"
#include "flash_prog.h"
#include "flash_map.h"
_Static_assert(LOG_SIZE%LOG_RECORD_SIZE==0,"log record alignment");
static uint32_t count;
static uint8_t active, dirty, compatible, io_error;
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void put32(uint8_t *p,uint32_t x) {for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));}
uint32_t bench_crc32(const uint8_t *p,uint32_t n) {
    uint32_t c=0xffffffffu;
    while(n--) {c^=*p++; for(unsigned j=0;j<8;j++)c=(c>>1)^(0xedb88320u & (0u-(c&1u)));}
    return ~c;
}
uint32_t bench_log_capacity(void) {return LOG_SIZE/LOG_RECORD_SIZE;}
uint32_t bench_log_count(void) {return count;}
uint8_t bench_log_flags(void) {return active|(dirty<<1)|((count==bench_log_capacity())<<2)|(compatible<<3)|(io_error<<4);}
void bench_log_init(void) {
    uint8_t b[LOG_RECORD_SIZE]; int tail=0;
    count=0; active=dirty=io_error=0; compatible=(uint8_t)flash_log_layout_ok();
    if(!compatible) return;
    for(uint32_t i=0;i<bench_log_capacity();i++) {
        if(!flash_log_read(i*LOG_RECORD_SIZE,b,sizeof b)) {dirty=io_error=1; return;}
        int blank=1; for(unsigned j=0;j<sizeof b;j++)if(b[j]!=0xffu){blank=0;break;}
        if(!tail && !blank && get32(b)==i && b[4]==1 && get32(b+60)==LOG_RECORD_MAGIC &&
           get32(b+56)==0 && get32(b+52)==bench_crc32(b,52)) {count++; continue;}
        tail=1;
        if(!blank) dirty=1;
    }
}
uint8_t bench_log_start(void) {
    if(!compatible) return LOG_UNSUPPORTED;
    if(active) return LOG_BUSY;
    if(count||dirty||io_error) return LOG_EMPTY_REQUIRED;
    active=1; return LOG_OK;
}
void bench_log_stop(void) {active=0;}
uint8_t bench_log_erase(void) {
    if(!compatible) return LOG_UNSUPPORTED;
    if(active) return LOG_BUSY;
    if(!flash_log_erase()) {bench_log_init();dirty=io_error=1;return LOG_IO;}
    bench_log_init();
    return (count||dirty||io_error)?LOG_IO:LOG_OK;
}
void bench_log_append(const uint8_t raw[48]) {
    if(!active) return;
    if(count>=bench_log_capacity()) {active=0;return;}
    uint8_t b[64], check[64]; uint32_t off=count*64;
    put32(b,count);for(unsigned i=0;i<48;i++)b[4+i]=raw[i];
    put32(b+52,bench_crc32(b,52));put32(b+56,0);put32(b+60,LOG_RECORD_MAGIC);
    if(raw[0]!=1 || !flash_log_program(off,b,60) || !flash_log_program(off+60,b+60,4) ||
       !flash_log_read(off,check,64)) {active=0;dirty=io_error=1;return;}
    for(unsigned i=0;i<64;i++)if(b[i]!=check[i]){active=0;dirty=io_error=1;return;}
    if(++count==bench_log_capacity())active=0;
}
int bench_log_read(uint32_t offset,uint8_t *out,uint32_t len) {
    uint32_t size=count*LOG_RECORD_SIZE;
    if(!compatible||active||offset>size||len>size-offset)return 0;
    return flash_log_read(offset,out,len);
}
