#include "sensor_bench.h"
#include "bench_log.h"
#include "board.h"
#include "bench_uart.h"
/* Independent, periodic sensor-only acquisition. No application feedback. */
static uint8_t cache[48];
static sensor_values_t imu,baro;
static uint32_t last,rate=10,imu_stamp,baro_stamp;
static int have_imu,have_baro;
uint32_t sensor_bench_rate(void){return rate;}
int sensor_bench_set_rate(uint32_t hz){if(hz<1||hz>20||(bench_log_flags()&1))return 0;rate=hz;return 1;}
static int fresh(int have,uint32_t stamp,uint32_t maxage){return have&&(board_millis()-stamp<=maxage);}
static uint32_t imu_age_max(void){return 1000u/rate+200u;}
static uint32_t baro_age_max(void){return 1000u/rate+1000u;}
static void put32(uint8_t *p,uint32_t x){for(unsigned i=0;i<4;i++)p[i]=(uint8_t)(x>>(8*i));}
static uint32_t fbits(float v){union{float f;uint32_t u;} b;b.f=v;return b.u;}
void sensor_bench_init(void){last=board_millis()-1000u;sensor_bench_poll();}
void sensor_bench_poll(void){
    uint32_t now=board_millis();if(now-last<1000u/rate)return;last=now;
    uint8_t raw[48]; sensor_values_t v;
    board_sensor_snapshot(raw);sensor_decode_raw(raw,&v);
    for(unsigned i=0;i<6;i++)cache[i]=raw[i];
    for(unsigned i=30;i<48;i++)cache[i]=raw[i];
    if(v.imu_valid){imu=v;imu_stamp=v.stamp_ms;have_imu=1;for(unsigned i=10;i<24;i++)cache[i]=raw[i];}
    if(v.baro_valid){baro=v;baro_stamp=v.stamp_ms;have_baro=1;for(unsigned i=24;i<30;i++)cache[i]=raw[i];}
    /* Record raw data and its per-acquisition validity, not the cached values. */
    if(!v.imu_valid)raw[1]&=(uint8_t)~4u;
    if(!v.baro_valid)raw[1]&=(uint8_t)~8u;
    uint32_t before=bench_log_count();
    bench_log_append(raw);
    uint32_t after=bench_log_count();
    bench_uart_sample(raw,after>before?before:UINT32_MAX);
}
void sensor_bench_latest(sensor_latest_t *out){
    if(!out)return;
    out->imu=imu; out->baro=baro;
    out->imu_fresh=(uint8_t)fresh(have_imu,imu_stamp,imu_age_max());
    out->baro_fresh=(uint8_t)fresh(have_baro,baro_stamp,baro_age_max());
}
void sensor_bench_snapshot(uint8_t out[48]){
    for(unsigned i=0;i<48;i++)out[i]=cache[i];
    out[1]&=3u;
    if(fresh(have_imu,imu_stamp,imu_age_max()))out[1]|=4;
    if(fresh(have_baro,baro_stamp,baro_age_max()))out[1]|=8;
    put32(out+6,board_millis());
}
/* index 0..8 physical quantities, 9..10 validity, 11..12 ages. */
int sensor_bench_value(unsigned i,uint32_t *bits){
    int iv=fresh(have_imu,imu_stamp,imu_age_max()),bv=fresh(have_baro,baro_stamp,baro_age_max());
    if(i<7){if(!iv)return 0;const float a[]={imu.imu_temp_c,imu.ax_g,imu.ay_g,imu.az_g,imu.gx_dps,imu.gy_dps,imu.gz_dps};*bits=fbits(a[i]);return 1;}
    if(i==7||i==8){if(!bv)return 0;*bits=fbits(i==7?baro.baro_temp_c:baro.pressure_pa);return 1;}
    if(i==9||i==10){*bits=(uint32_t)(i==9?iv:bv);return 1;}
    if(i==11||i==12){*bits=(i==11?have_imu:have_baro)?board_millis()-(i==11?imu_stamp:baro_stamp):0xffffffffu;return 1;}
    return 0;
}
