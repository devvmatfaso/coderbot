#include <assert.h>
#include <pigpio.h>

#include "gpio.h"
#include "fsm.h"
#include "encoder.h"
#include "motor.h"

#define DEBOUNCE_THRESH_US 30

int debounce(int gpio, encoder_t* enc, uint32_t now) {
	uint32_t* last = (gpio == enc->a.pin) ? &(enc->a.prev_us): &(enc->b.prev_us);
	uint32_t elapsed = now - *last;
	if(elapsed < DEBOUNCE_THRESH_US){
		return 1;
	}
	*last = now;
	return 0;
}

void fw(encoder_t* enc){
	enc->dir = DIR_FW;
	enc->ticks += 1;
}

void bw(encoder_t* enc) {
	enc->dir = DIR_BW;
	enc->ticks -= 1;
}

void isr(int gpio, int level, uint32_t now, void* userdata){
	encoder_t* enc = (encoder_t*)userdata;
	if(debounce(gpio, enc, now)) return;
	if(gpio == enc->a.pin){
		enc->a.level = level;
		if(level == PI_HIGH) {
		 	//0x -> 1x 
		 	// 01 -> 11 B>A
		 	// 00 -> 10 A>B
			(enc->b.level == PI_HIGH) ? bw(enc) : fw(enc);
		} else {
			(enc->b.level == PI_LOW) ? bw(enc) : fw(enc);
		}
	} else if (gpio == enc->b.pin){
		enc->b.level = level;
		// x0 - x1 
		// 00 -> 01 B >A
		// 10 -> 11 A >B
		if(level == PI_HIGH) {
			(enc->a.level == PI_LOW) ? bw(enc) : fw(enc);
		} else {
		// x1 -> x0
		// 11 -> 10 B >A
		// 01 -> 00 A >B
			(enc->a.level == PI_HIGH) ? bw(enc) : fw(enc);
		}
	}
}
