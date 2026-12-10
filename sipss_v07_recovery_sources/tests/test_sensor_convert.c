#include <assert.h>
#include <math.h>
#include <stdint.h>
#include "sensor_bench.h"
int main(void){
    uint8_t b[48]={1,15,0x47,0x10,0x76};sensor_values_t v;
    b[6]=123;b[12]=8;b[14]=0xf8;b[18]=0x40;b[20]=0xc0;
    b[30]=2;b[31]=0x8f;b[32]=0xff;b[33]=0x18;b[34]=0x6a;
    sensor_decode_raw(b,&v);
    assert(v.imu_valid&&v.baro_valid&&v.stamp_ms==123);
    assert(v.ax_g==1&&v.ay_g==-1&&v.gx_dps==1000&&v.gy_dps==-1000);
    assert(v.pressure_pa==100000&&v.baro_temp_c==20);
    b[10]=0x80;sensor_decode_raw(b,&v);assert(!v.imu_valid&&v.baro_valid);
    b[1]=3;sensor_decode_raw(b,&v);assert(!v.imu_valid&&!v.baro_valid);
    return 0;
}
