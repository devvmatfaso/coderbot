#ifndef _GPIO_H_
#define _GPIO_H_

#define E_DUTY_CYC_OUT_OF_RANGE 10
#define E_INVALID_CODE 20

#define GPIO_HIGH 1
#define GPIO_LOW 0

enum gpiov5 {
  PIN_LEFT_FORWARD = 17, // L293DD Pin 2, Ch.1
  PIN_LEFT_BACKWARD = 18, // L293DD Pin 9, Ch.2
  PIN_RIGHT_FORWARD = 23, // Pin 12, Ch.3
  PIN_RIGHT_BACKWARD = 22, // Pin 19, Ch.4
  PIN_ENCODER_LEFT_A = 14,
  PIN_ENCODER_LEFT_B = 15,
  PIN_ENCODER_RIGHT_A = 24,
  PIN_ENCODER_RIGHT_B = 25
};

typedef enum gpiov5 gpio_t;

#endif //_GPIO_H_

