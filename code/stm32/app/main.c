#include "board.h"
#include "can.h"
#include "motor.h"

void firmware_main(void)
{
    motor_stop();
    clock_init();
    motor_init();
    bool online = can_init();
    SysTick->LOAD = 64000 - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    for (;;) {
        if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
            motor_tick();
            if (!online) online = can_init();
        }
        if (online) can_poll();
    }
}
