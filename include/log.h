#ifndef _LOG_H_
#define _LOG_H_

#define MAX_LOG_SAMPLES 50000

typedef struct {
    double time_ms, ticks, ticks50ms, target_speed, actual_speed, control_action, x, y, theta, avg_speed;
} log_record_t;

log_record_t log_buffer[MAX_LOG_SAMPLES];
int log_index = 0; 

#endif //_LOG_H_
