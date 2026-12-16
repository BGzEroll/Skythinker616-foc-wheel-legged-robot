#include "board.h"
#include "can.h"
#include "encoder.h"
#include "motor.h"

extern "C" void firmware_main(void)
{
    motor_stop();
    clock_init();
    motor_init();
    bool online = can_init();
    for (;;) {
        encoder_poll();
        if (!online) online = can_init();
    }
}
