#include "hub.h"

void app_main(void)
{
    config_init();
    motor_init();
    wifi_init();
    web_init();
}
