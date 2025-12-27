#include "esp_log.h"

#include "zb_switch8.h"

void app_main(void)
{
    // Zigbee + 8 endpoints + MOSFET pulse outputs
    zb_switch8_start();
}
