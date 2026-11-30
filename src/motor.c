#include "motor.h"

void motor_gpio_init(const motor_t * motor) {
  // FW
  gpioSetMode(motor->pin_fw, PI_OUTPUT);
  gpioSetPWMrange(motor->pin_fw, MAX_DUTY_CYC);
  gpioSetPWMfrequency(motor->pin_fw, PWM_FREQ);
  // BW
  gpioSetMode(motor->pin_bw, PI_OUTPUT);
  gpioSetPWMrange(motor->pin_bw, MAX_DUTY_CYC);
  gpioSetPWMfrequency(motor->pin_bw, PWM_FREQ);
}

void motor_gpio_reset(const motor_t* motor) {
  gpioWrite(motor->pin_fw, 0);
  gpioWrite(motor->pin_bw, 0);
}

int motor_gpio_move(const motor_t* motor, uint32_t duty_cycle) {
  if (duty_cycle > MAX_DUTY_CYC) return E_DUTY_CYC_OUT_OF_RANGE;
  if (motor->dir == DIR_BW) {
    gpioWrite(motor->pin_fw, 0);
    gpioPWM(motor->pin_bw, duty_cycle);
  } else {
    gpioWrite(motor->pin_bw, 0);
    gpioPWM(motor->pin_fw, duty_cycle);
  }
  return 0;
}
