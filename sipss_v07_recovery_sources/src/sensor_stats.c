#include "sensor_stats.h"
#include <math.h>
#include <string.h>

bool sensor_stats_init(sensor_stats_t *s, uint8_t dim) {
    if (!s || dim == 0u || dim > SENSOR_STATS_MAX_DIM) return false;
    memset(s, 0, sizeof(*s));
    s->dim = dim;
    return true;
}
bool sensor_stats_push(sensor_stats_t *s, const float *sample) {
    if (!s || !sample || s->dim == 0u || s->dim > SENSOR_STATS_MAX_DIM ||
        s->n >= SENSOR_STATS_MAX_SAMPLES) return false;
    for (uint8_t i=0; i<s->dim; ++i) if (!isfinite(sample[i])) return false;
    sensor_stats_t next = *s;
    float d[3] = {0};
    ++next.n;
    for (uint8_t i=0; i<next.dim; ++i) {
        d[i] = sample[i] - s->mean[i];
        next.mean[i] += d[i]/(float)next.n;
        if (!isfinite(next.mean[i])) return false;
    }
    /* Symmetric rank-one Welford update. */
    float w = (float)s->n/(float)next.n;
    for (uint8_t i=0; i<next.dim; ++i) {
        for (uint8_t j=i; j<next.dim; ++j) {
            float v = next.m2[i][j] + w*d[i]*d[j];
            if (!isfinite(v)) return false;
            next.m2[i][j] = next.m2[j][i] = v;
        }
    }
    *s = next;
    return true;
}
bool sensor_stats_cov(const sensor_stats_t *s, float out[3][3]) {
    if (!s || !out || s->dim == 0u || s->dim > SENSOR_STATS_MAX_DIM || s->n < 2u) return false;
    memset(out, 0, sizeof(float)*9u);
    for (uint8_t i=0; i<s->dim; ++i)
        for (uint8_t j=0; j<s->dim; ++j)
            out[i][j] = s->m2[i][j]/(float)(s->n-1u);
    return true;
}
