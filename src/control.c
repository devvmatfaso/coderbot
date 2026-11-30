#include "control.h"
#include "motor.h"

#include <errno.h>
#include <unistd.h>

void update(params_t* p, double diff) {
	p->travel_mm = p->ticks * p->mmPerTick;
	p->totalTravel_mm += p->travel_mm;

	p->speed_mm_s = p->travel_mm / diff;
	
	p->error_mm_s = p->tgtSpeed_mm_s - p->speed_mm_s;
	p->iError_mm_s += p->error_mm_s * diff;
	p->dError_mm_s = (p->error_mm_s - p->prevError_mm_s) / diff;
	p->prevError_mm_s = p->error_mm_s;

	p->controlAction = p->dutyCyc_pc + (p->error_mm_s * KP) + (p->iError_mm_s * KI) + (p->dError_mm_s * KD);
}

bool clamp(params_t* p) {
	if(p->controlAction > 1.f) {
		p->controlAction = 1.f;
		p->clamp_events++;
	} else if(p->controlAction < 0.f) {
		p->controlAction = 0.1f;
		p->clamp_events++;
	}
	
	return(p->clamp_events > MAX_CLAMPING_EVENTS);
}

