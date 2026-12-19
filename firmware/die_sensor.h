#pragma once
#include <stdint.h>
/* Raw readings and calibration words use 12-bit ADC codes. Both factory
 * temperature points and the internal reference were measured at 3000 mV. */
enum { SENSOR_OK=0, SENSOR_INIT=1, SENSOR_TIMEOUT=2, SENSOR_CAL=3,
       SENSOR_RANGE=4, SENSOR_STALE=5, SENSOR_DEFAULT_MS=500 };
typedef struct {uint16_t t30,t130,vref;} FactoryCal;
typedef struct {
    uint32_t tick;
    uint16_t seq,period_ms,vref_mv,ts_raw,ref_raw;
    int16_t temp_dC;
    uint8_t code;
} DieReading;
static inline int period_ok(uint16_t n) {
    return n==50 || n==100 || n==200 || n==500 || n==1000;
}
static inline unsigned convert_die(DieReading *r,FactoryCal c) {
    r->temp_dC=0; r->vref_mv=0;
    if(!c.t30 || c.t30>=c.t130 || c.t130>=4095 || !c.vref || c.vref>=4095)
        return SENSOR_CAL;
    if(!r->ts_raw || r->ts_raw>=4095 || !r->ref_raw || r->ref_raw>=4095) return SENSOR_RANGE;
    uint32_t mv=(3000u*c.vref+r->ref_raw/2u)/r->ref_raw;
    if(mv<1600u || mv>3600u) return SENSOR_RANGE;
    int64_t n=((int64_t)r->ts_raw*c.vref-(int64_t)r->ref_raw*c.t30)*1000;
    int32_t d=(int32_t)r->ref_raw*(c.t130-c.t30);
    int64_t temp=300+(n+(n>=0?d/2:-d/2))/d;
    if(temp < -400 || temp>1500) return SENSOR_RANGE;
    r->temp_dC=(int16_t)temp;
    r->vref_mv=(uint16_t)mv;
    return SENSOR_OK;
}
static inline uint8_t reading_code(const DieReading *r,uint32_t now) {
    if(!r->period_ms) return SENSOR_INIT;
    if(r->code) return r->code;
    return (uint32_t)(now-r->tick)>2u*r->period_ms+20u ? SENSOR_STALE:SENSOR_OK;
}
