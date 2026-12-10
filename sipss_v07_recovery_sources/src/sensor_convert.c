#include "sensor_bench.h"
static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static int32_t sx(uint32_t u, unsigned n) {
    uint32_t sign=1u<<(n-1); return (u&sign)?(int32_t)(u&~sign)-(int32_t)sign:(int32_t)u;
}
static int32_t be16(const uint8_t *p) {return sx(((uint32_t)p[0]<<8)|p[1],16);}
static int32_t be24(const uint8_t *p) {return sx(((uint32_t)p[0]<<16)|((uint32_t)p[1]<<8)|p[2],24);}
void sensor_decode_raw(const uint8_t raw[48], sensor_values_t *v) {
    *v=(sensor_values_t){0};
    if(raw[0]!=1) return;
    v->stamp_ms=le32(raw+6);
    if((raw[1]&5)==5) {
        int32_t a[7]; unsigned i;
        for(i=0;i<7;i++) {a[i]=be16(raw+10+2*i); if(a[i]==-32768) break;}
        if(i==7) {
            v->imu_valid=1; v->imu_temp_c=a[0]/132.48f+25.0f;
            v->ax_g=a[1]/2048.0f; v->ay_g=a[2]/2048.0f; v->az_g=a[3]/2048.0f;
            v->gx_dps=a[4]*(2000.0f/32768.0f); v->gy_dps=a[5]*(2000.0f/32768.0f); v->gz_dps=a[6]*(2000.0f/32768.0f);
        }
    }
    if((raw[1]&10)==10) {
        const uint8_t *b=raw+30;
        int32_t c0=sx(((uint32_t)b[0]<<4)|(b[1]>>4),12);
        int32_t c1=sx(((uint32_t)(b[1]&15)<<8)|b[2],12);
        int32_t c00=sx(((uint32_t)b[3]<<12)|((uint32_t)b[4]<<4)|(b[5]>>4),20);
        int32_t c10=sx(((uint32_t)(b[5]&15)<<16)|((uint32_t)b[6]<<8)|b[7],20);
        int32_t c01=be16(b+8),c11=be16(b+10),c20=be16(b+12),c21=be16(b+14),c30=be16(b+16);
        float p=be24(raw+24)/524288.0f, t=be24(raw+27)/524288.0f;
        v->baro_temp_c=c0*0.5f+c1*t;
        v->pressure_pa=c00+p*(c10+p*(c20+p*c30))+t*c01+t*p*(c11+p*c21);
        v->baro_valid=1;
    }
}
