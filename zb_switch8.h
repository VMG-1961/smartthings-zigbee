#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Start Zigbee stack for an 8-output remote (single Zigbee endpoint).
 *
 * For SmartThings Hub v2 we intentionally expose a *single* Zigbee endpoint so
 * the hub creates ONE device (not 8 separate "Zigbee Switch <Number>" devices).
 *
 * The Edge driver sends ZCL Scenes "Recall Scene" where Scene ID 1..8 maps to
 * outputs 1..8. On each Recall Scene the matching GPIO is pulsed.
 */
void zb_switch8_start(void);

#ifdef __cplusplus
}
#endif
