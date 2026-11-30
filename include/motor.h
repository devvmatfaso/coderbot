#ifndef _MOTOR_H_
#define _MOTOR_H_

#include <pigpio.h>
#include <stdint.h>

#include "gpio.h"

#define PWM_FREQ 100
#define MAX_DUTY_CYC 255

#define DIR_FW 0
#define DIR_BW 1

typedef struct {
  gpio_t pin_fw, pin_bw;
  uint8_t dir;
} motor_t;

void motor_gpio_init(const motor_t*);
void motor_gpio_reset(const motor_t*);
int motor_gpio_move(const motor_t*, uint32_t);

#endif
