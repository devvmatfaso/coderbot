#ifndef _FSM_H_
#define _FSM_H_

#include "encoder.h"
#include "motor.h"

void isr(int gpio, int level, uint32_t now, void*userdata);

#endif //_FSM_H_
