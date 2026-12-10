#include <assert.h>
#include <stdint.h>
#include <string.h>
#include "bench_log.h"
#include "flash_map.h"
#include "flash_prog.h"
static uint8_t mem[LOG_SIZE];
static int layout=1,fail_commit;
int flash_log_layout_ok(void){return layout;}
int flash_log_read(uint32_t o,uint8_t *p,uint32_t n){if(!layout||o>LOG_SIZE||n>LOG_SIZE-o)return 0;memcpy(p,mem+o,n);return 1;}
int flash_log_program(uint32_t o,const uint8_t *p,uint32_t n){
    if(!layout||o>LOG_SIZE||n>LOG_SIZE-o)return 0;
    if(fail_commit&&n==4)return 0;
    for(uint32_t i=0;i<n;i++)if(mem[o+i]!=255)return 0;
    memcpy(mem+o,p,n);return 1;
}
int flash_log_erase(void){memset(mem,255,sizeof mem);return layout;}
int main(void){
    uint8_t raw[48]={1,15,0x47,0x10,0x76}, b[64];
    assert(bench_crc32((const uint8_t*)"123456789",9)==0xcbf43926u);
    memset(mem,255,sizeof mem);bench_log_init();assert(bench_log_flags()==8);assert(bench_log_capacity()==4096);
    assert(bench_log_start()==0);assert(bench_log_erase()==4);bench_log_append(raw);assert(bench_log_count()==1);
    assert(!bench_log_read(0,b,64));bench_log_stop();assert(bench_log_read(0,b,64));assert(!memcmp(b+4,raw,48));
    assert(!bench_log_read(64,b,1));assert(!bench_log_read(0xffffffff,b,1));
    bench_log_init();assert(bench_log_count()==1&&bench_log_start()==7);assert(bench_log_erase()==0);
    assert(bench_log_start()==0);bench_log_append(raw);fail_commit=1;bench_log_append(raw);
    assert(bench_log_count()==1&&(bench_log_flags()&16));bench_log_init();assert(bench_log_count()==1&&(bench_log_flags()&2));
    fail_commit=0;assert(bench_log_erase()==0);assert(bench_log_start()==0);
    for(unsigned i=0;i<bench_log_capacity();i++)bench_log_append(raw);
    assert(bench_log_count()==4096&&bench_log_flags()==12);bench_log_append(raw);assert(bench_log_count()==4096);
    bench_log_init();assert(bench_log_count()==4096&&bench_log_flags()==12);
    mem[64+4]^=1;bench_log_init();assert(bench_log_count()==1&&(bench_log_flags()&2));
    layout=0;bench_log_init();assert(!bench_log_count()&&bench_log_start()==5&&bench_log_erase()==5);
    layout=1;memset(mem,255,sizeof mem);mem[LOG_SIZE-1]=1;bench_log_init();assert(bench_log_count()==0&&(bench_log_flags()&2));
    return 0;
}
