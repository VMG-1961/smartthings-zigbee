#pragma once
#include "driver/gpio.h"

/* Endpoints (SmartThings): EP1..EP8 */
#define ZB_SW8_ENDPOINT_MIN 1
#define ZB_SW8_ENDPOINT_MAX 8

/* GPIO outputs (active-low pulse) for each endpoint.
 * Index 0 is unused (kept as GPIO_NUM_NC for direct indexing by endpoint number).
 *
 * Mapping based on your signal layout:
 *  EP1: Up_cmd   -> GPIO4
 *  EP2: Dwn_cmd  -> GPIO8
 *  EP3: Next_cmd -> GPIO25
 *  EP4: Prev_cmd -> GPIO10
 *  EP5: GO_cmd   -> GPIO11
 *  EP6: F1_cmd   -> GPIO12
 *  EP7: F2_cmd   -> GPIO22
 *  EP8: F3_cmd   -> GPIO14
 */
static const gpio_num_t ZB_SW8_OUT_GPIO[ZB_SW8_ENDPOINT_MAX + 1] = {
    GPIO_NUM_NC,
    GPIO_NUM_4,
    GPIO_NUM_8,
    GPIO_NUM_25,
    GPIO_NUM_10,
    GPIO_NUM_11,
    GPIO_NUM_12,
    GPIO_NUM_22,
    GPIO_NUM_14,
};
