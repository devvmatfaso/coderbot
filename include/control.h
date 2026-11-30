#ifndef _CONTROL_H_
#define _CONTROL_H_

#include <time.h>
#include <pigpio.h>
#include <stdbool.h>

#include "timer.h"

#define KP 0.01f
#define KI 0.005f 
#define KD 0.0001f

#define TICKS_PER_REVOLUTION 3840
#define CONTROL_RATE_MS 50
#define MAX_CLAMPING_EVENTS 50

typedef struct {
	int ticks, prevTicks;
	int clamp_events;
	double dutyCyc_pc, travel_mm, totalTravel_mm, speed_mm_s, tgtSpeed_mm_s, speed_filt_mm_s;
	double error_mm_s, iError_mm_s, dError_mm_s, prevError_mm_s;
	double controlAction;
	const float mmPerTick;
} params_t;

void update(params_t*, double);
bool clamp(params_t*);

#endif
