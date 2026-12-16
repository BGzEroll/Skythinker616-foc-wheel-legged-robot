#pragma once
enum class Fault : unsigned { none, command, encoder, speed, timeout, deadline, bus };
void motor_trip(Fault reason);
#include <stdbool.h>
#include "params.h"

void motor_init(void);
void motor_config(unsigned slot, const Params *p);
int motor_busy(void);
void motor_stop(void);
void motor_identify(void);
void motor_command(unsigned slot, int speed, unsigned flags);
void motor_uq(int16_t counts);
void motor_field(uint16_t phase, unsigned counts);
WheelFeedback motor_feedback(unsigned seq);
void motor_query(unsigned key, uint32_t words[2]);
