#include "sensor_stats.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static void eq(float a,float b){assert(fabsf(a-b)<1e-5f);}
int main(void){
    sensor_stats_t s; float c[3][3];
    assert(!sensor_stats_init(&s,0)); assert(sensor_stats_init(&s,3));
    assert(!sensor_stats_cov(&s,c));
    float a[]={1,2,5}, b[]={2,4,5}, d[]={3,6,5};
    assert(sensor_stats_push(&s,a)); assert(!sensor_stats_cov(&s,c));
    assert(sensor_stats_push(&s,b)); assert(sensor_stats_push(&s,d));
    assert(sensor_stats_cov(&s,c)); eq(s.mean[0],2); eq(s.mean[1],4); eq(s.mean[2],5);
    eq(c[0][0],1); eq(c[1][1],4); eq(c[0][1],2); eq(c[1][0],2); eq(c[2][2],0);
    float invalid[]={NAN,0,0}; assert(!sensor_stats_push(&s,invalid)); assert(s.n==3);
    assert(sensor_stats_init(&s,1)); float x[]={97480},y[]={97482};
    assert(sensor_stats_push(&s,x)); assert(sensor_stats_push(&s,y)); assert(sensor_stats_cov(&s,c)); eq(c[0][0],2);
    printf("OK: mean, covariance, symmetry, invalid data, reset, scalar channel\n");
    return 0;
}
