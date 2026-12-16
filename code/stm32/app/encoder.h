#pragma once
#include <stdint.h>

/* angle 和 rate 分别为 Q12 编码器计数和 Q12 计数/ms。 */
typedef struct {
    unsigned stamp, raw;
    int angle, rate, speed;  // speed 为 Q16 rad/s
} Rotor;

void encoder_init(void);
void encoder_configure(int pll, int sf, int fth, bool wheel);
bool encoder_configured(void);
void encoder_poll(void);
Rotor encoder_latest(void);
void encoder_record(void);
uint32_t encoder_stat(unsigned key);
void encoder_trace(unsigned index, uint32_t words[2]);
void encoder_release(void);
