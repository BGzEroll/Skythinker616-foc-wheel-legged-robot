#pragma once
#include <stdbool.h>
#include "can_protocol.h"

void motor_init(void);
void motor_stop(void);
void motor_tick(void);
void motor_identify(void);
bool motor_feedback(unsigned seq, FeedbackFrame *feedback);
