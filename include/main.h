/*
 * main.h
 *
 *  Created on: 2026 Feb 13
 *      Author: djz
 */

#ifndef INCLUDE_MAIN_H_
#define INCLUDE_MAIN_H_

#include "at32f403a_407.h"

extern volatile uint32_t system_tick;   // Global millisecond tick counter

void systick_init(void);                // Call this once after clock config


#endif /* INCLUDE_MAIN_H_ */
