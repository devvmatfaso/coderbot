#include <stdio.h>
#include <unistd.h>
#include <pigpio.h>
#include <errno.h>

#include "fsm.h"
#include "encoder.h"
#include "gpio.h"
#include "motor.h"
#include "control.h"
#include "timer.h"
#include "odometry.h"
#include "log.h"

#define MM_PER_TICK_L 0.0533f
#define MM_PER_TICK_R 0.0549f
int check = 2; //0 sx pwm, dx pid, 1 dx pwm sx pid

motor_t mot_l = {PIN_LEFT_FORWARD, PIN_LEFT_BACKWARD, DIR_FW};
motor_t mot_r = {PIN_RIGHT_FORWARD, PIN_RIGHT_BACKWARD, DIR_FW};

encoder_t enc_l = {{PIN_ENCODER_LEFT_A, 0, GPIO_LOW}, {PIN_ENCODER_LEFT_B, 0, GPIO_LOW}, 0, 0};
encoder_t enc_r = {{PIN_ENCODER_RIGHT_A, 0, GPIO_LOW}, {PIN_ENCODER_RIGHT_B, 0, GPIO_LOW}, 0, 0};

typedef struct {
	float speed_mm_s, dutyCyc_pc;
} target_t;

void control(float distFromGoal_mm, target_t l_tgt, target_t r_tgt) {
	params_t left  = {
		.dutyCyc_pc = l_tgt.dutyCyc_pc,
		.tgtSpeed_mm_s = l_tgt.speed_mm_s, 
		.mmPerTick = MM_PER_TICK_L
	};
	params_t right = {
		.dutyCyc_pc = r_tgt.dutyCyc_pc, 
		.tgtSpeed_mm_s = r_tgt.speed_mm_s, 
		.mmPerTick = MM_PER_TICK_R
	};

	if (check == 0) 
		motor_gpio_move(&mot_l, left.dutyCyc_pc  * MAX_DUTY_CYC); 
	else if (check == 1)  
		motor_gpio_move(&mot_r, right.dutyCyc_pc * MAX_DUTY_CYC);


	int i = 0;
	int prev_tick_l_win = enc_l.ticks;
	int prev_tick_r_win = enc_r.ticks;
	int prev_tick_l_log = enc_l.ticks;
	int prev_tick_r_log = enc_r.ticks;

	timespec_t ts_start = ts_get();
	timespec_t ts_win = ts_start;
	timespec_t ts_prev = ts_start;

	while (distFromGoal_mm > right.totalTravel_mm) {
		timespec_t ts_begin;
		ts_update(&ts_begin);

		timespec_t ts_log = ts_delta(&ts_prev);
		double dt_log = (double)ts_log.tv_sec + (double)ts_log.tv_nsec / 1000000000.0;
		ts_prev = ts_begin;

		timespec_t ts_elapsed = ts_delta(&ts_start);
		double time_ms = (double)ts_elapsed.tv_sec * 1000.0 + (double)ts_elapsed.tv_nsec / 1000000.0;

		i++;

		if (check == 0) {
			int cur_r = enc_r.ticks;
			right.ticks = cur_r - prev_tick_r_log;
			prev_tick_r_log = cur_r;
			right.travel_mm  = right.ticks * right.mmPerTick;
			right.speed_mm_s = right.travel_mm / dt_log;
		} else {
			int cur_l = enc_l.ticks;
			left.ticks = cur_l - prev_tick_l_log;
			prev_tick_l_log = cur_l;
			left.travel_mm  = left.ticks * left.mmPerTick;
			left.speed_mm_s = left.travel_mm / dt_log;
		}

		if (log_index < MAX_LOG_SAMPLES) {
			if (check == 0) {
				log_buffer[log_index].time_ms = time_ms;
				log_buffer[log_index].ticks = right.ticks;
				log_buffer[log_index].target_speed = right.tgtSpeed_mm_s;
				log_buffer[log_index].actual_speed = right.speed_mm_s;

			} else {
				log_buffer[log_index].time_ms = time_ms;
				log_buffer[log_index].ticks = left.ticks;
				log_buffer[log_index].target_speed = left.tgtSpeed_mm_s;
				log_buffer[log_index].actual_speed = left.speed_mm_s;
			}
			log_index++;
		}

		if (i == CONTROL_RATE_MS) {
			timespec_t ts_dt_win = ts_delta(&ts_win);
			double dt_win = (double)ts_dt_win.tv_sec + (double)ts_dt_win.tv_nsec / 1000000000.0;
			ts_win = ts_begin;

			if (check == 0) {
				int cur_r = enc_r.ticks;
				right.ticks = cur_r - prev_tick_r_win;
				prev_tick_r_win = cur_r;

				update(&right, dt_win);

				right.speed_filt_mm_s = right.speed_mm_s;

				if (clamp(&right))
					 return;

				motor_gpio_move(&mot_r, (uint32_t)(right.controlAction * MAX_DUTY_CYC));

				log_buffer[log_index].time_ms = time_ms;
				log_buffer[log_index].ticks50ms = right.ticks;
				log_buffer[log_index].control_action = right.controlAction;
				log_buffer[log_index].avg_speed = right.speed_filt_mm_s;
			}
			else if (check == 1) {
				int cur_l = enc_l.ticks;
				left.ticks = cur_l - prev_tick_l_win;	
				prev_tick_l_win = cur_l;

				update(&left, dt_win);
				left.speed_filt_mm_s = left.speed_mm_s;

				if (clamp(&left)) 
					return;

				motor_gpio_move(&mot_l, (uint32_t)(left.controlAction * MAX_DUTY_CYC));
				
				log_buffer[log_index].time_ms = time_ms;
				log_buffer[log_index].ticks50ms = left.ticks;
				log_buffer[log_index].control_action = left.controlAction;
				log_buffer[log_index].avg_speed = left.speed_filt_mm_s;
			}
			else{
				int cur_l = enc_l.ticks;
				left.ticks = cur_l - prev_tick_l_win;	
				prev_tick_l_win = cur_l;

				int cur_r = enc_r.ticks;
				right.ticks = cur_r - prev_tick_r_win;	
				prev_tick_r_win = cur_r;

				update(&left, dt_win);
				update(&right, dt_win);

				left.speed_filt_mm_s = left.speed_mm_s;

				if (clamp(&left)) 
					return;
				if (clamp(&right)) 
					return;

				motor_gpio_move(&mot_l, (uint32_t)(left.controlAction * MAX_DUTY_CYC));
				motor_gpio_move(&mot_r, (uint32_t)(right.controlAction * MAX_DUTY_CYC));

				log_buffer[log_index].time_ms = time_ms;
				log_buffer[log_index].ticks50ms = left.ticks;
				log_buffer[log_index].control_action = left.controlAction;
				log_buffer[log_index].avg_speed = left.speed_filt_mm_s;
			}
			i = 0;
		}

		timespec_t ts_loop = ts_delta(&ts_begin);
		long sleep_us = (1 * 1000) - ((long)ts_loop.tv_sec * 1000000L + ts_loop.tv_nsec / 1000L);

		if (sleep_us > 0) {
			if (usleep((useconds_t) sleep_us)) {
				if (errno == EINTR) puts("-- USLEEP INTERRUPTED --");
				else exit(EXIT_FAILURE);
			}
		}
	}
	motor_gpio_reset(&mot_l);
	motor_gpio_reset(&mot_r);
}

void pwm(float duty_pc, float seconds) {
	int prev_tick_l = 0;
	int prev_tick_r = 0;
	
	motor_gpio_move(&mot_l, (uint32_t)(duty_pc * MAX_DUTY_CYC));
	motor_gpio_move(&mot_r, (uint32_t)(duty_pc * MAX_DUTY_CYC));

	timespec_t ts_start = ts_get();
	double t_ms = 0.0;
	timespec_t ts_prev = ts_start;

	while (t_ms < seconds * 1000.0) {
		timespec_t ts_begin;
		ts_update(&ts_begin);

		timespec_t ts_diff = ts_delta(&ts_prev);
		double diff_s = (double)ts_diff.tv_sec + (double)ts_diff.tv_nsec / 1000000000.0;
		ts_prev = ts_begin;

		timespec_t ts_elapsed = ts_delta(&ts_start);
		t_ms = (double)ts_elapsed.tv_sec * 1000.0 + (double)ts_elapsed.tv_nsec / 1000000.0;

		int cur_tick_l = enc_l.ticks;
		int cur_tick_r = enc_r.ticks;

		double speed_l = (cur_tick_l - prev_tick_l) * MM_PER_TICK_L / diff_s;
		double speed_r = (cur_tick_r - prev_tick_r) * MM_PER_TICK_R / diff_s;
		prev_tick_l = cur_tick_l;
		prev_tick_r = cur_tick_r;

		if (log_index < MAX_LOG_SAMPLES) {
			log_buffer[log_index].time_ms = t_ms;
			log_buffer[log_index].ticks = cur_tick_l;
			log_buffer[log_index].target_speed = speed_l;
			log_buffer[log_index].actual_speed = speed_r;
			log_index++;
		}

		timespec_t ts_loop = ts_delta(&ts_begin);
		long sleep_us = (long)(CONTROL_RATE_MS * 1000) - ((long)ts_loop.tv_sec * 1000000L + ts_loop.tv_nsec / 1000L);

		if (sleep_us > 0)
			usleep((useconds_t) sleep_us);
	}

	motor_gpio_reset(&mot_l);
	motor_gpio_reset(&mot_r);
}

void init() {
  if (gpioInitialise() < 0) 
  	exit(EXIT_FAILURE);

  motor_gpio_init(&mot_l);
  motor_gpio_init(&mot_r);

  encoder_gpio_init(&enc_l);
  encoder_gpio_init(&enc_r);

  encoder_gpio_register_isr(&enc_l, isr);
  encoder_gpio_register_isr(&enc_r, isr);
}

void terminate() {
  motor_gpio_reset(&mot_l);
  motor_gpio_reset(&mot_r);

  encoder_gpio_cancel_isr(&enc_l);
  encoder_gpio_cancel_isr(&enc_r);
  
  gpioTerminate();
}

int main() {	    
	const float td_mm = 1000.f;
	const target_t tl = {.speed_mm_s = 108.0f, .dutyCyc_pc = 0.5f};
	const target_t tr = {.speed_mm_s = 110.0f, .dutyCyc_pc = 0.5f};

	init();
	atexit(terminate);

	control(td_mm, tl, tr);
	
	/*
	if (gpioInitialise() < 0) 
		return 1;
	encoder_gpio_init(&enc_r);
	encoder_gpio_register_isr(&enc_r, isr);
	encoder_gpio_init(&enc_l);
	encoder_gpio_register_isr(&enc_l, isr);
	
	enc_r.ticks = 0;
	enc_l.ticks = 0;
	puts("vai");
	getchar();

	printf("tick R: %ld\n", (long)enc_r.ticks);
	printf("tick L: %ld\n", (long)enc_l.ticks);

	encoder_gpio_cancel_isr(&enc_r);
	encoder_gpio_cancel_isr(&enc_l);
	gpioTerminate();
	return 0;
	*/

	//pwm(0.5f, 10.0f);
	
	printf("time_ms,ticks,ticks50ms,target_speed,actual_speed,control_action,avg_speed\n");
	    
    for (int i = 0; i < log_index; i++) {
            printf("%f,%f,%f,%f,%f,%f,%f\n", 
                   log_buffer[i].time_ms, 
                   log_buffer[i].ticks,
				   log_buffer[i].ticks50ms,
                   log_buffer[i].target_speed, 
                   log_buffer[i].actual_speed, 
                   log_buffer[i].control_action,
				   log_buffer[i].avg_speed);
    }
    
  	exit(EXIT_SUCCESS);	
  	
}
