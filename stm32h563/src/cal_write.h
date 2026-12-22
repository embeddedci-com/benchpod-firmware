#ifndef CAL_WRITE_H
#define CAL_WRITE_H
#include "adc_cal.h"

typedef struct { int conn_id; const char *json; } cal_write_args_t;
int cal_write_entry(void *ctx);
void calibrate_reply(int conn_id, const adc_reading_t *rd, const adc_cal_gain_meas_t *gm);
#endif
