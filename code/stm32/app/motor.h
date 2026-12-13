#pragma once
#include <stdbool.h>
#include "params.h"

void motor_init(void);
void motor_config(unsigned slot, const Params *p);
int motor_busy(void);
void motor_stop(void);
void motor_identify(void);
void motor_command(unsigned slot, int speed, unsigned flags);
void motor_field(uint16_t phase, uint8_t amplitude);
bool motor_feedback(unsigned seq, WheelFeedback *feedback);
void motor_query(unsigned key, uint32_t words[2]);
