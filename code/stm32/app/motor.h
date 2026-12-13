#pragma once
#include <stdbool.h>
#include "can_protocol.h"

void motor_init(void);
void motor_stop(void);
void motor_identify(void);
void motor_command(unsigned slot, int speed, unsigned flags);
bool motor_feedback(unsigned seq, WheelFeedback *feedback);
void motor_query(unsigned key, uint32_t words[2]);
