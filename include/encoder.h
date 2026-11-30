#ifndef _ENCODER_H_
#define _ENCODER_H_

#include <pigpio.h>
#include <stdatomic.h>
#include <stdint.h>

#include "gpio.h"

typedef struct{
	const gpio_t pin;
	unsigned int prev_us;
	int level;
} chan_t;

typedef struct{
	chan_t a,b;	
	uint8_t dir;
 	atomic_long ticks;
} encoder_t;

static inline void encoder_gpio_init(const encoder_t* enc){
	gpioSetMode(enc->a.pin, PI_INPUT);
	gpioSetPullUpDown(enc->a.pin, PI_PUD_DOWN);
	gpioSetMode(enc->b.pin, PI_INPUT);
	gpioSetPullUpDown(enc->b.pin, PI_PUD_DOWN);
}

static inline void encoder_gpio_register_isr(const encoder_t* enc, gpioAlertFuncEx_t isr){
	gpioSetAlertFuncEx(enc->a.pin, isr, (void*)enc);
	gpioSetAlertFuncEx(enc->b.pin, isr,(void*)enc);
} 
static inline void encoder_gpio_cancel_isr(const encoder_t* enc){
	gpioSetAlertFunc(enc->a.pin, NULL);
	gpioSetAlertFunc(enc->b.pin, NULL);
}

#endif //_ENCODER_H_

