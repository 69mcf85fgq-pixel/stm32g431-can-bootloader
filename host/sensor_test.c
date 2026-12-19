#include "../firmware/die_sensor.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    const FactoryCal f={1000,1340,1650};
    DieReading a={.ts_raw=1000,.ref_raw=1650,.tick=0xFFFFFFFCu,.period_ms=50u};
    assert(convert_die(&a,f)==SENSOR_OK && a.temp_dC==300 && a.vref_mv==3000);
    a.ts_raw=1340;
    assert(convert_die(&a,f)==SENSOR_OK && a.temp_dC==1300);
    a.ts_raw=1170;
    assert(convert_die(&a,f)==SENSOR_OK && a.temp_dC==800);
    a.ts_raw=830;
    assert(convert_die(&a,f)==SENSOR_OK && a.temp_dC==-200);
    a.ts_raw=1000;a.ref_raw=1500;
    assert(convert_die(&a,f)==SENSOR_OK && a.temp_dC==594 && a.vref_mv==3300);
    a.ref_raw=0;
    assert(convert_die(&a,f)==SENSOR_RANGE && a.vref_mv==0 && a.temp_dC==0);
    a.ref_raw=1650;
    assert(convert_die(&a,(FactoryCal){1200,1200,1650})==SENSOR_CAL);
    assert(convert_die(&a,(FactoryCal){0,0,0xffff})==SENSOR_CAL);
    assert(!period_ok(49) && period_ok(50) && period_ok(100) && period_ok(200));
    assert(period_ok(500) && period_ok(1000) && !period_ok(1001) && !period_ok(0));
    assert(reading_code(&a,116)==SENSOR_OK && reading_code(&a,117)==SENSOR_STALE);
    a.code=SENSOR_TIMEOUT;
    assert(reading_code(&a,117)==SENSOR_TIMEOUT);
    puts("PASS sensor factory points, signed/negative, reference correction, faults, periods and tick wrap");
}