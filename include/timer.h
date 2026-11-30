// timer.h

#ifndef TIMER_H
#define TIMER_H

#include <time.h>
#include <stdlib.h>
#include <stdio.h>

#define TIMESOURCE CLOCK_MONOTONIC

typedef struct timespec timespec_t;

static void ts_update(timespec_t* const upd) {
	if(clock_gettime(TIMESOURCE, upd) < 0) {
		perror("gettime: ");
		exit(EXIT_FAILURE);
	}
}

static timespec_t ts_get() {
	timespec_t ts;
	ts_update(&ts);
	return ts;
}

static timespec_t ts_delta(const timespec_t* const then) {
	timespec_t now, diff;
	now = ts_get();
	diff.tv_sec = now.tv_sec - then->tv_sec;
	diff.tv_nsec = now.tv_nsec - then->tv_nsec;
    if (diff.tv_nsec < 0) {
        --diff.tv_sec;
        diff.tv_nsec += 1000000000L; //' +1sec
    }
	return diff;
}

#endif
