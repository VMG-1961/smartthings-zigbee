#include "zb_switch8.h"

#include <string.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nvs_flash.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"

#include "nvs.h"

#include "driver/gpio.h"

#include "gpio_map.h"

#include "esp_zigbee_core.h"
#include "esp_zigbee_cluster.h"
#include "esp_zigbee_endpoint.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "esp_zigbee_attribute.h"
#include "zcl/esp_zigbee_zcl_basic.h"
#include "zcl/esp_zigbee_zcl_scenes.h"
#include "nwk/esp_zigbee_nwk.h"

static const char *TAG = "zb_sw8";

// Persistently bump the Zigbee outgoing NWK frame counter across boots.
//
// Why this exists:
//  - Zigbee security requires monotonically increasing outgoing frame counters.
//  - If power is removed abruptly, the stack may not have a chance to commit the
//    latest counter value to zb_storage.
//  - On the next boot, the device may reuse an older counter and the coordinator
//    can reject all secured frames, making rejoin fail after a power cut.
//
// Mitigation strategy:
//  - Maintain an application-owned monotonic counter in NVS.
//  - At every boot (before joining), set the Zigbee NWK frame counter to the
//    bumped value.
//
// Notes:
//  - This does NOT affect device identity and does not require re-pairing.
//  - This is safe to call while not on a network.

#ifndef ZB_SW8_FC_BUMP_STEP
#define ZB_SW8_FC_BUMP_STEP (10000U)
#endif

static void zb_sw8_bump_nwk_frame_counter(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("zb_sw8", NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed for frame counter bump: %s", esp_err_to_name(err));
        return;
    }

    uint32_t fc = 0;
    err = nvs_get_u32(h, "nwk_fc", &fc);
    if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
        ESP_LOGW(TAG, "NVS get nwk_fc failed: %s", esp_err_to_name(err));
        nvs_close(h);
        return;
    }

    // Ensure monotonicity across boots.
    const uint32_t new_fc = fc + ZB_SW8_FC_BUMP_STEP;
    err = nvs_set_u32(h, "nwk_fc", new_fc);
    if (err == ESP_OK) {
        (void)nvs_commit(h);
    }
    nvs_close(h);

    // Apply to Zigbee stack PIB (only valid before the device is on a network).
    err = esp_zb_nwk_set_frame_counter(new_fc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_zb_nwk_set_frame_counter(%u) failed: %s", (unsigned)new_fc, esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "NWK frame counter bumped -> %u", (unsigned)new_fc);
    }
}

// Persist a small amount of debug state across resets to help diagnose
// unexpected reboots (e.g., brownout/watchdog) that may happen right after a
// command pulse.
RTC_DATA_ATTR static uint32_t s_last_evt_magic = 0;
RTC_DATA_ATTR static uint32_t s_last_evt_uptime_ms = 0;
RTC_DATA_ATTR static uint16_t s_last_evt_scene = 0xFFFF;
RTC_DATA_ATTR static uint16_t s_last_evt_group = 0xFFFF;
RTC_DATA_ATTR static uint8_t  s_last_evt_ep = 0;
RTC_DATA_ATTR static uint8_t  s_last_evt_src = 0; // 1=RecallScene, 2=OnOff, 3=Other

static bool s_outputs_enabled = true;

// Returns true if the given GPIO is held LOW continuously for hold_ms.
// Used only for debugging (e.g., a "safe mode" that disables output pulses).
static bool zb_sw8_gpio_held_low_ms(gpio_num_t gpio, uint32_t hold_ms)
{
    if (gpio == GPIO_NUM_NC) {
        return false;
    }

    gpio_config_t conf = {
        .pin_bit_mask = (1ULL << (uint32_t)gpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&conf) != ESP_OK) {
        return false;
    }

    const uint32_t t0 = esp_log_timestamp();
    while ((esp_log_timestamp() - t0) < hold_ms) {
        if (gpio_get_level(gpio) != 0) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return true;
}

static const char *zb_sw8_reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:   return "UNKNOWN";
    case ESP_RST_POWERON:   return "POWERON";
    case ESP_RST_EXT:       return "EXT";
    case ESP_RST_SW:        return "SW";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "(other)";
    }
}


/**
 * @brief Start BDB commissioning from Zigbee context.
 *
 * esp_zb_scheduler_alarm() delivers a void* argument; we pass the commissioning mode
 * cast through uintptr_t.
 */
// Pulse duration for each command (momentary output).
// Requirement: "натискання" = drive LOW for 0.5 s.
#ifndef PULSE_MS
#define PULSE_MS 500
#endif

// Zigbee primary channel mask: all Zigbee channels 11..26
#ifndef PRIMARY_CHANNEL_MASK
// Zigbee 2.4 GHz channels 11..26
#define PRIMARY_CHANNEL_MASK 0x07FFF800U
#endif

// Development helper: erase Zigbee NVRAM (zb_storage partition) at every boot.
// Set to 0 for normal operation after commissioning.
#ifndef ZB_SW8_ERASE_NVRAM_AT_START
#define ZB_SW8_ERASE_NVRAM_AT_START 0
#endif

// Zigbee endpoint of this device.
// We intentionally expose a single Zigbee endpoint so SmartThings creates ONE device.
#ifndef ZB_SW8_CONTROL_ENDPOINT
#define ZB_SW8_CONTROL_ENDPOINT 1
#endif



// Retry network steering while not joined.
//
// Rationale: after a power-cycle the device can end up "not factory-new" but
// also "not joined" (e.g. coordinator lost state, moved to a new hub/account,
// brown-out during commissioning). In that case we allow a limited recovery
// window where we still attempt network steering.
#ifndef ZB_SW8_STEERING_RETRY_MS
#define ZB_SW8_STEERING_RETRY_MS 5000U
#endif

static bool s_enable_steering_retry = false;
static uint32_t s_last_steer_ms = 0;

// Grace window after reboot for previously-joined devices.
// If the device has valid persisted network context, the Zigbee stack can typically rejoin
// without network steering (which often requires the hub to be in pairing mode).
// During this window we suppress automatic steering retries to avoid interfering with rejoin.
static bool s_rejoin_grace_active = false;
static uint32_t s_rejoin_grace_until_ms = 0;

// Tunables
#define REJOIN_GRACE_MS   (20000U)

/* ================= Cold-boot join robustness =================
 *
 * Observed on some ESP32-H2 "Super Mini" boards / USB-C power setups:
 *  - After a full power cut, the first boot sometimes fails to re-attach to the
 *    existing Zigbee network (joined=0), while a manual reset succeeds.
 *
 * In practice this often correlates with power-rail or RF/clock settling time.
 * Instead of forcing software resets (which can create hard-to-debug loops and
 * exacerbates NWK frame-counter persistence issues), we add a small delay ONLY
 * on power-on/brownout resets before starting the Zigbee stack.
 */
#ifndef ZB_SW8_COLD_BOOT_START_DELAY_MS
#define ZB_SW8_COLD_BOOT_START_DELAY_MS (1500U)
#endif

#ifndef ZB_SW8_COLD_BOOT_START_DELAY_ENABLE
#define ZB_SW8_COLD_BOOT_START_DELAY_ENABLE 1
#endif
/* ================================================================ */

#ifndef ZB_SW8_RECOVERY_STEER_WINDOW_MS
#define ZB_SW8_RECOVERY_STEER_WINDOW_MS 60000U
#endif
static uint32_t s_boot_ms = 0;

// Optional local actions (factory reset button at boot).
// IMPORTANT:
//  - Many ESP32-H2 "Super Mini" boards repurpose GPIO9 in hardware designs.
//  - If GPIO9 is connected to anything that can pull it low (e.g., MOSFET gate pulldown),
//    using it as a "hold BOOT to factory reset" input will cause unintended resets.
//
// Therefore this feature is DISABLED by default. Enable it only if you have a dedicated
// button wired to a GPIO that is not loaded by external pull-downs.
#ifndef ZB_SW8_ENABLE_LOCAL_FACTORY_RESET
#define ZB_SW8_ENABLE_LOCAL_FACTORY_RESET 0
#endif

#ifndef ZB_SW8_FACTORY_RESET_BTN_GPIO
#define ZB_SW8_FACTORY_RESET_BTN_GPIO GPIO_NUM_NC
#endif

#ifndef ZB_SW8_FACTORY_RESET_HOLD_MS
#define ZB_SW8_FACTORY_RESET_HOLD_MS 3000U
#endif

// Command indicator LED: toggle on every received command (scene recall / OnOff).
// Default: GPIO13. Change via -DZB_SW8_LED_GPIO=GPIO_NUM_X
#ifndef ZB_SW8_LED_GPIO
#define ZB_SW8_LED_GPIO GPIO_NUM_13
#endif

// Set to 1 if your LED is wired active-low.
#ifndef ZB_SW8_LED_ACTIVE_LOW
// Your provided schematic shows: GPIO13 -> series resistor -> LED -> GND.
// That topology is **active-high** (GPIO=1 lights LED), so keep the default = 0.
// If your particular module has an active-low onboard LED, override via:
//   -DZB_SW8_LED_ACTIVE_LOW=1
#define ZB_SW8_LED_ACTIVE_LOW 0
#endif

// If LED GPIO overlaps with a command output GPIO, LED is disabled by default
// to avoid affecting external circuitry. Set to 1 to force-enable.
#ifndef ZB_SW8_LED_ALLOW_CONFLICT
#define ZB_SW8_LED_ALLOW_CONFLICT 1
#endif

static bool zb_sw8_gpio_is_used_as_output(gpio_num_t pin)
{
    for (uint8_t ep = ZB_SW8_ENDPOINT_MIN; ep <= ZB_SW8_ENDPOINT_MAX; ep++) {
        if (ZB_SW8_OUT_GPIO[ep] == pin) {
            return true;
        }
    }
    return false;
}

static bool s_led_enabled = false;
static bool s_led_on = false;
static esp_timer_handle_t s_led_pulse_timer = NULL;

// ------------------------------- Network state LED --------------------------------
// Uses the same LED GPIO (ZB_SW8_LED_GPIO) to indicate Zigbee network membership.
// Target: ESP-IDF 5.3 + esp-zigbee-lib 1.6.8.
//
// LED patterns (GPIO13 by default):
//  - FACTORY_NEW / NOT_JOINED: fast blink (~3 Hz) -> pairing needed
//  - JOINING / REJOINING:      slow blink (~1 Hz) -> steering in progress
//  - JOINED:                   LED OFF in idle; command pulses are allowed
//  - LEFT:                     double-blink every ~2 s
//
// Notes:
//  - While not JOINED, the NetLED "owns" the LED and suppresses command pulses.

#ifndef ZB_SW8_NETLED_ENABLE
#define ZB_SW8_NETLED_ENABLE 1
#endif

#ifndef ZB_SW8_NETLED_TICK_MS
#define ZB_SW8_NETLED_TICK_MS 100U
#endif

typedef enum {
    ZB_SW8_NETLED_FACTORY_NEW = 0,
    ZB_SW8_NETLED_JOINING,
    ZB_SW8_NETLED_JOINED,
    ZB_SW8_NETLED_LEFT,
} zb_sw8_netled_state_t;

static zb_sw8_netled_state_t s_netled_state = ZB_SW8_NETLED_FACTORY_NEW;
static bool s_netled_override = true;
static esp_timer_handle_t s_netled_timer = NULL;
static uint32_t s_netled_tick = 0;

static void zb_sw8_netled_apply_override(bool on);
static void zb_sw8_netled_timer_cb(void *arg);
static void zb_sw8_netled_start(void);
static void zb_sw8_netled_stop(void);
static void zb_sw8_netled_set_state(zb_sw8_netled_state_t st, const char *reason);


static void zb_sw8_led_apply(void)
{
    if (!s_led_enabled) {
        return;
    }
    const gpio_num_t led_gpio = ZB_SW8_LED_GPIO;
    int level = s_led_on ? 1 : 0;
#if ZB_SW8_LED_ACTIVE_LOW
    level = s_led_on ? 0 : 1;
#endif
    gpio_set_level(led_gpio, level);
}

#if ZB_SW8_NETLED_ENABLE
static void zb_sw8_netled_apply_override(bool on)
{
    if (!s_led_enabled) {
        return;
    }
    s_led_on = on;
    zb_sw8_led_apply();
}

static void zb_sw8_netled_timer_cb(void *arg)
{
    (void)arg;

    if (!s_led_enabled) {
        return;
    }

    if (!s_netled_override) {
        // Should not be running in JOINED state, but keep LED off if it does.
        zb_sw8_netled_apply_override(false);
        return;
    }

    s_netled_tick++;

    bool on = false;
    switch (s_netled_state) {
    case ZB_SW8_NETLED_FACTORY_NEW:
        // ~3 Hz blink: toggle at 100 ms steps -> ON at ticks 0,2,4,... (approx)
        on = ((s_netled_tick % 2U) == 0U);
        break;

    case ZB_SW8_NETLED_JOINING:
        // ~1 Hz blink: 500 ms ON, 500 ms OFF with 100 ms tick.
        on = ((s_netled_tick / 5U) % 2U) ? true : false;
        break;

    case ZB_SW8_NETLED_LEFT: {
        // Double blink every 2s:
        // 0-200ms ON, 200-400ms OFF, 400-600ms ON, 600-2000ms OFF
        const uint32_t t_ms = (s_netled_tick * ZB_SW8_NETLED_TICK_MS) % 2000U;
        on = (t_ms < 200U) || (t_ms >= 400U && t_ms < 600U);
        break;
    }

    case ZB_SW8_NETLED_JOINED:
    default:
        on = false;
        break;
    }

    zb_sw8_netled_apply_override(on);
}

static void zb_sw8_netled_start(void)
{
    if (!s_led_enabled) {
        return;
    }
    if (s_netled_timer == NULL) {
        const esp_timer_create_args_t targs = {
            .callback = &zb_sw8_netled_timer_cb,
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "zb_sw8_netled",
        };
        esp_err_t terr = esp_timer_create(&targs, &s_netled_timer);
        if (terr != ESP_OK) {
            ESP_LOGW(TAG, "NetLED timer create failed: %s", esp_err_to_name(terr));
            s_netled_timer = NULL;
            return;
        }
    }
    if (!esp_timer_is_active(s_netled_timer)) {
        (void)esp_timer_start_periodic(s_netled_timer, (uint64_t)ZB_SW8_NETLED_TICK_MS * 1000ULL);
    }
}

static void zb_sw8_netled_stop(void)
{
    if (s_netled_timer && esp_timer_is_active(s_netled_timer)) {
        (void)esp_timer_stop(s_netled_timer);
    }
}

static void zb_sw8_netled_set_state(zb_sw8_netled_state_t st, const char *reason)
{
    if (s_netled_state == st) {
        return;
    }
    s_netled_state = st;
    s_netled_tick = 0;

    switch (st) {
    case ZB_SW8_NETLED_JOINED:
        s_netled_override = false;
        zb_sw8_netled_stop();
        zb_sw8_netled_apply_override(false);
        break;

    default:
        s_netled_override = true;
        zb_sw8_netled_start();
        break;
    }

    ESP_LOGI(TAG, "NetLED -> %d (%s)", (int)st, (reason ? reason : ""));
}
#endif // ZB_SW8_NETLED_ENABLE


static void zb_sw8_led_toggle(void)
{
    if (!s_led_enabled) {
        return;
    }
    s_led_on = !s_led_on;
    zb_sw8_led_apply();
    ESP_LOGI(TAG, "LED(GPIO%u) toggle -> %s (level=%d)", (unsigned)ZB_SW8_LED_GPIO,
             s_led_on ? "ON" : "OFF", gpio_get_level(ZB_SW8_LED_GPIO));
}

static void zb_sw8_led_set(bool on)
{
    if (!s_led_enabled) {
        return;
    }
    s_led_on = on;
    zb_sw8_led_apply();
    ESP_LOGI(TAG, "LED(GPIO%u) set -> %s (level=%d)", (unsigned)ZB_SW8_LED_GPIO,
             s_led_on ? "ON" : "OFF", gpio_get_level(ZB_SW8_LED_GPIO));
}

static void zb_sw8_led_pulse_timer_cb(void *arg)
{
    (void)arg;
    zb_sw8_led_set(false);
}

static void zb_sw8_led_pulse_ms(uint32_t pulse_ms)
{
    if (!s_led_enabled) {
        return;
    }
#if ZB_SW8_NETLED_ENABLE
    if (s_netled_override) {
        return; // net state indication owns LED while not joined
    }
#endif
    if (s_led_pulse_timer) {
        esp_timer_stop(s_led_pulse_timer);
    }
    zb_sw8_led_set(true);
    if (s_led_pulse_timer) {
        esp_timer_start_once(s_led_pulse_timer, (uint64_t)pulse_ms * 1000ULL);
    }
}

static void zb_sw8_led_init(void)
{
    const gpio_num_t led_gpio = ZB_SW8_LED_GPIO;
    const int pin = (int)led_gpio;
    if (led_gpio == GPIO_NUM_NC || pin < 0 || pin >= GPIO_NUM_MAX) {
        return;
    }

    if (zb_sw8_gpio_is_used_as_output(led_gpio) && !ZB_SW8_LED_ALLOW_CONFLICT) {
        ESP_LOGW(TAG, "LED GPIO %d conflicts with an output mapping; LED indication is disabled", pin);
        return;
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << (uint32_t)pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&io_conf);

    s_led_enabled = true;
    s_led_on = false;
    zb_sw8_led_apply();

    // Create one-shot timer used by zb_sw8_led_pulse_ms().
    if (s_led_pulse_timer == NULL) {
        const esp_timer_create_args_t targs = {
            .callback = &zb_sw8_led_pulse_timer_cb,
            .arg = NULL,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "zb_sw8_led_pulse",
        };
        esp_err_t terr = esp_timer_create(&targs, &s_led_pulse_timer);
        if (terr != ESP_OK) {
            ESP_LOGW(TAG, "LED pulse timer create failed: %s", esp_err_to_name(terr));
            s_led_pulse_timer = NULL;
        }
    }
#if ZB_SW8_NETLED_ENABLE
    // Default to "not joined" indication until Zigbee commissioning updates the state.
    zb_sw8_netled_set_state(ZB_SW8_NETLED_FACTORY_NEW, "boot");
#endif
}

// Short boot-time LED sanity blink (independent of Zigbee receive path).
// This helps verify GPIO13/LED wiring even when the device is not joined and
// therefore receives no Zigbee commands.
#ifndef ZB_SW8_LED_BOOT_BLINK
#define ZB_SW8_LED_BOOT_BLINK 1
#endif

#if ZB_SW8_LED_BOOT_BLINK
static void zb_sw8_led_boot_blink_task(void *arg)
{
    (void)arg;
    // If LED init failed for any reason, do nothing.
    if (!s_led_enabled) {
        vTaskDelete(NULL);
        return;
    }

    // 8 toggles @ 150 ms = ~1.2 s total.
    for (int i = 0; i < 8; i++) {
        zb_sw8_led_toggle();
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    // Leave LED OFF (logical), so later command toggles are easy to see.
    s_led_on = false;
    zb_sw8_led_apply();
    ESP_LOGI(TAG, "LED boot blink done");
    vTaskDelete(NULL);
}
#endif

// Hold BOOT (GPIO9 on most ESP32-H2 modules) at power-on to disable all external
// output pulses. This helps diagnose resets caused by external loads or wiring.
// SAFE MODE input (hold LOW at boot to disable external pulses).
// Default DISABLED because a floating GPIO (no external circuit) can be read as LOW
// long enough to unintentionally latch SAFE MODE.
#ifndef ZB_SW8_SAFE_MODE_BTN_GPIO
#define ZB_SW8_SAFE_MODE_BTN_GPIO GPIO_NUM_NC
#endif
#ifndef ZB_SW8_SAFE_MODE_HOLD_MS
#define ZB_SW8_SAFE_MODE_HOLD_MS 800
#endif

#if ZB_SW8_ENABLE_LOCAL_FACTORY_RESET
static bool zb_sw8_boot_held_ms(uint32_t hold_ms)
{
    const gpio_num_t btn_gpio = ZB_SW8_FACTORY_RESET_BTN_GPIO;
    const int btn = (int)btn_gpio;

    // GPIO_NUM_NC is -1; guard before using it in shifts.
    if (btn_gpio == GPIO_NUM_NC || btn < 0 || btn >= GPIO_NUM_MAX) {
        return false;
    }

    // If the user mapped an output to the BOOT GPIO, do not touch it here.
    if (zb_sw8_gpio_is_used_as_output(btn_gpio)) {
        ESP_LOGW(TAG, "BOOT GPIO %d is used as an output; factory-reset hold is disabled", btn);
        return false;
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << (uint32_t)btn),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&io_conf);
    vTaskDelay(pdMS_TO_TICKS(10));

    // Active-low BOOT button.
    if (gpio_get_level(btn_gpio) != 0) {
        return false;
    }

    const uint32_t step_ms = 50U;
    uint32_t waited = 0;
    while (waited < hold_ms) {
        vTaskDelay(pdMS_TO_TICKS(step_ms));
        waited += step_ms;
        if (gpio_get_level(btn_gpio) != 0) {
            return false;
        }
    }
    return true;
}
#endif // ZB_SW8_ENABLE_LOCAL_FACTORY_RESET


static void zb_sw8_maybe_retry_steering(void)
{
    if (!s_enable_steering_retry) {
        return;
    }
    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);

    // Rejoin grace: for previously-joined devices we first allow the stack to
    // perform an automatic rejoin using persisted network context. During this
    // time we suppress network steering to avoid interfering with rejoin.
    if (s_rejoin_grace_until_ms != 0) {
        if (now_ms < s_rejoin_grace_until_ms) {
            return;
        }
        // Grace expired: allow steering attempts from this point onward.
        s_rejoin_grace_until_ms = 0;
        ESP_LOGW(TAG, "Rejoin grace expired; falling back to network steering (hub may need pairing mode)");
    }

    // If the device is already joined, stop any background steering retries.
    // Starting commissioning while joined can destabilize the stack and may
    // lead to spurious disconnects.
    if (esp_zb_bdb_dev_joined()) {
        s_enable_steering_retry = false;
        s_rejoin_grace_until_ms = 0;
        return;
    }

    // Recovery behavior: if we are NOT factory-new but also not joined, we still
    // attempt steering for a limited window after boot.
    const bool factory_new = esp_zb_bdb_is_factory_new();
    if (!factory_new) {
        if (s_boot_ms == 0) {
            s_boot_ms = now_ms;
        }
        if ((now_ms - s_boot_ms) > ZB_SW8_RECOVERY_STEER_WINDOW_MS) {
            return;
        }
    }
    if ((now_ms - s_last_steer_ms) < ZB_SW8_STEERING_RETRY_MS) {
        return;
    }
    s_last_steer_ms = now_ms;
    ESP_LOGI(TAG, "BDB: network steering (retry)");
#if ZB_SW8_NETLED_ENABLE
    zb_sw8_netled_set_state(ZB_SW8_NETLED_JOINING, "steering");
#endif
    esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
}

// SmartThings/Edge fingerprint strings (ZCL Basic cluster, Pascal-style strings).
#ifndef ZB_SW8_MANUFACTURER_NAME
#define ZB_SW8_MANUFACTURER_NAME "VIKTG"
#endif

#ifndef ZB_SW8_MODEL_IDENTIFIER
#define ZB_SW8_MODEL_IDENTIFIER "ZB_SWITCH8"
#endif

#ifndef ZB_SW8_ZCL_STR_MAX
#define ZB_SW8_ZCL_STR_MAX 32
#endif

static uint8_t s_zcl_manuf_name[1 + ZB_SW8_ZCL_STR_MAX];
static uint8_t s_zcl_model_id[1 + ZB_SW8_ZCL_STR_MAX];

static void zb_sw8_prepare_basic_strings(void)
{
    memset(s_zcl_manuf_name, 0, sizeof(s_zcl_manuf_name));
    memset(s_zcl_model_id, 0, sizeof(s_zcl_model_id));
    size_t n = strlen(ZB_SW8_MANUFACTURER_NAME);
    if (n > ZB_SW8_ZCL_STR_MAX) {
        n = ZB_SW8_ZCL_STR_MAX;
    }
    s_zcl_manuf_name[0] = (uint8_t)n;
    memcpy(&s_zcl_manuf_name[1], ZB_SW8_MANUFACTURER_NAME, n);

    n = strlen(ZB_SW8_MODEL_IDENTIFIER);
    if (n > ZB_SW8_ZCL_STR_MAX) {
        n = ZB_SW8_ZCL_STR_MAX;
    }
    s_zcl_model_id[0] = (uint8_t)n;
    memcpy(&s_zcl_model_id[1], ZB_SW8_MODEL_IDENTIFIER, n);
}

static void zb_sw8_add_basic_fingerprint(esp_zb_ep_list_t *ep_list, uint8_t ep)
{
    // IMPORTANT:
    // The "*_cluster_create()" helpers typically create an attribute list containing
    // only mandatory attributes. ManufacturerName and ModelIdentifier are NOT
    // mandatory, so attempting to set them with esp_zb_zcl_set_attribute_val() may
    // fail with "unsupported attribute".
    //
    // Correct approach: explicitly ADD these attributes to the Basic cluster
    // attribute list before registering the endpoint.

    esp_zb_cluster_list_t *cluster_list = esp_zb_ep_list_get_ep(ep_list, ep);
    if (cluster_list == NULL) {
        ESP_LOGW(TAG, "Cannot find endpoint %u to add Basic fingerprint", ep);
        return;
    }

    esp_zb_attribute_list_t *basic_attr_list =
        esp_zb_cluster_list_get_cluster(cluster_list, ESP_ZB_ZCL_CLUSTER_ID_BASIC, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    if (basic_attr_list == NULL) {
        ESP_LOGW(TAG, "Cannot find Basic cluster on endpoint %u to add fingerprint", ep);
        return;
    }

    // ZCL Basic strings are Pascal-style strings (length byte + content).
    esp_zb_basic_cluster_add_attr(basic_attr_list, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, s_zcl_manuf_name);
    esp_zb_basic_cluster_add_attr(basic_attr_list, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, s_zcl_model_id);

    ESP_LOGI(TAG, "Basic fingerprint configured: manufacturer=%s model=%s", ZB_SW8_MANUFACTURER_NAME,
             ZB_SW8_MODEL_IDENTIFIER);
}

// -------------------------------- GPIO (momentary pulse) --------------------------------

typedef struct {
    uint8_t endpoint;
} pulse_ctx_t;

static esp_timer_handle_t s_pulse_timer[ZB_SW8_ENDPOINT_MAX + 1];
static pulse_ctx_t s_pulse_ctx[ZB_SW8_ENDPOINT_MAX + 1];

static void pulse_timer_cb(void *arg)
{
    const pulse_ctx_t *ctx = (const pulse_ctx_t *)arg;
    const uint8_t ep = ctx->endpoint;
    if (ep < ZB_SW8_ENDPOINT_MIN || ep > ZB_SW8_ENDPOINT_MAX) {
        return;
    }
    const gpio_num_t pin = ZB_SW8_OUT_GPIO[ep];
    if (pin == GPIO_NUM_NC) {
        return;
    }
    // Release pulse: active-low output -> drive HIGH.
    gpio_set_level(pin, 1);
}

static void gpio_outputs_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 0,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    for (uint8_t ep = ZB_SW8_ENDPOINT_MIN; ep <= ZB_SW8_ENDPOINT_MAX; ep++) {
        const gpio_num_t pin = ZB_SW8_OUT_GPIO[ep];
        if (pin == GPIO_NUM_NC) {
            continue;
        }
        io_conf.pin_bit_mask |= (1ULL << pin);
    }

    // Pre-charge output registers HIGH *before* switching pins to output mode.
    // This reduces the risk of a short LOW glitch at reset/power-on.
    for (uint8_t ep = ZB_SW8_ENDPOINT_MIN; ep <= ZB_SW8_ENDPOINT_MAX; ep++) {
        const gpio_num_t pin = ZB_SW8_OUT_GPIO[ep];
        if (pin == GPIO_NUM_NC) {
            continue;
        }
        gpio_set_level(pin, 1);
    }

    ESP_ERROR_CHECK(gpio_config(&io_conf));

    // Default output idle state: active-low -> idle HIGH.
    for (uint8_t ep = ZB_SW8_ENDPOINT_MIN; ep <= ZB_SW8_ENDPOINT_MAX; ep++) {
        const gpio_num_t pin = ZB_SW8_OUT_GPIO[ep];
        if (pin == GPIO_NUM_NC) {
            continue;
        }
        gpio_set_level(pin, 1);

        s_pulse_ctx[ep].endpoint = ep;
        const esp_timer_create_args_t targs = {
            .callback = pulse_timer_cb,
            .arg = &s_pulse_ctx[ep],
            .dispatch_method = ESP_TIMER_TASK,
            .name = "pulse",
            .skip_unhandled_events = true,
        };
        ESP_ERROR_CHECK(esp_timer_create(&targs, &s_pulse_timer[ep]));
    }
}

// Optional boot self-test: sequentially pulse all outputs so wiring can be verified on a scope.
// NOTE: This runs before Zigbee starts.
#ifndef ZB_SW8_BOOT_PULSE_TEST
#define ZB_SW8_BOOT_PULSE_TEST 0
#endif

#if ZB_SW8_BOOT_PULSE_TEST
static void zb_sw8_boot_pulse_test(void)
{
    ESP_LOGW(TAG, "BOOT TEST: pulsing all outputs (active-low) for scope verification");
    for (uint8_t ep = ZB_SW8_ENDPOINT_MIN; ep <= ZB_SW8_ENDPOINT_MAX; ep++) {
        const gpio_num_t pin = ZB_SW8_OUT_GPIO[ep];
        if (pin == GPIO_NUM_NC) {
            continue;
        }
        ESP_LOGW(TAG, "BOOT TEST: EP%u -> GPIO%d LOW 200ms", (unsigned)ep, (int)pin);
        gpio_set_level(pin, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
        gpio_set_level(pin, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    ESP_LOGW(TAG, "BOOT TEST: done");
}
#endif

static void pulse_start(uint8_t endpoint)
{
    if (endpoint < ZB_SW8_ENDPOINT_MIN || endpoint > ZB_SW8_ENDPOINT_MAX) {
        return;
    }
    const gpio_num_t pin = ZB_SW8_OUT_GPIO[endpoint];
    if (pin == GPIO_NUM_NC) {
        return;
    }

    // Optional debug "safe mode": keep Zigbee running, but do not touch external loads.
    if (!s_outputs_enabled) {
        ESP_LOGW(TAG, "Outputs disabled (SAFE MODE): ignoring pulse for endpoint %u (pin %d)", endpoint, (int)pin);
        return;
    }

    // LED indication is handled in the Zigbee command handler (single visible pulse)
    // to avoid double-toggles that are too fast to see.

    // Active-low pulse: drive LOW then schedule HIGH.
    gpio_set_level(pin, 0);

    if (s_pulse_timer[endpoint]) {
        (void)esp_timer_stop(s_pulse_timer[endpoint]);
        ESP_ERROR_CHECK(esp_timer_start_once(s_pulse_timer[endpoint], (uint64_t)PULSE_MS * 1000ULL));
    }
}

// -------------------------------- Zigbee --------------------------------

static esp_err_t zb_sw8_scenes_recall_handler(const esp_zb_zcl_recall_scene_message_t *msg)
{
    ESP_RETURN_ON_FALSE(msg, ESP_FAIL, TAG, "RecallScene: NULL");

    /* NOTE:
     * SmartThings is using Scenes.RecallScene as a "button command" transport.
     * We do NOT require scenes to exist in the Zigbee Scenes table.
     * Some stacks return ZCL status NOT_FOUND (0x8B / 139). We still execute the command.
     */
    if (msg->info.status != ESP_ZB_ZCL_STATUS_SUCCESS) {
        ESP_LOGW(TAG, "RecallScene: ZCL status %d (ignored)", msg->info.status);
    }

    const uint8_t id = msg->scene_id;

    // Persist minimal context across resets to diagnose reboots that happen
    // immediately after a command pulse.
    s_last_evt_magic = 0x53573838u; // 'SW88'
    s_last_evt_uptime_ms = esp_log_timestamp();
    s_last_evt_src = 1; // RecallScene
    s_last_evt_group = msg->group_id;
    s_last_evt_scene = id;
    s_last_evt_ep = id; // 1..8 (maps to outputs/endpoints in this project)

    // We use Scene ID 1..8 as an index to our 8 outputs.
    if (id < 1 || id > 8) {
        ESP_LOGW(TAG, "RecallScene: unsupported scene_id=%u (ignored)", id);
        return ESP_OK;
    }

    ESP_LOGI(TAG, "RecallScene: group=%u scene=%u -> pulse output %u", msg->group_id, id, id);

    // Test indicator: visible pulse on GPIO13 (shared with Cmd output on your board)
    zb_sw8_led_pulse_ms(120);

    pulse_start(id);
    return ESP_OK;
}

static esp_err_t zb_action_handler(esp_zb_core_action_callback_id_t callback_id, const void *message)
{
    switch (callback_id) {
    case ESP_ZB_CORE_SCENES_RECALL_SCENE_CB_ID:
        return zb_sw8_scenes_recall_handler((const esp_zb_zcl_recall_scene_message_t *)message);

    case ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID: {
        // Backward compatible: if someone sends OnOff to our single endpoint,
        // we pulse output #1.
        const esp_zb_zcl_set_attr_value_message_t *msg = (const esp_zb_zcl_set_attr_value_message_t *)message;
        if (!msg) {
            return ESP_OK;
        }
        if (msg->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF &&
            msg->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID) {
            ESP_LOGI(TAG, "OnOff attribute set -> pulse output 1");
            pulse_start(1);
        }
        return ESP_OK;
    }

    default:
        ESP_LOGD(TAG, "Unhandled Zigbee action 0x%x", callback_id);
        return ESP_OK;
    }
}


void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    if (!signal_struct || !signal_struct->p_app_signal) {
        return;
    }

    const esp_zb_app_signal_type_t sig_type = (esp_zb_app_signal_type_t)(*signal_struct->p_app_signal);
    const esp_err_t err_status = signal_struct->esp_err_status;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Zigbee stack initialized; starting BDB initialization");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;

    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT: {
        const bool factory_new = esp_zb_bdb_is_factory_new();
        const bool joined = esp_zb_bdb_dev_joined();

        ESP_LOGI(TAG, "BDB: device start/reboot; factory_new=%d joined=%d status=%s",
                 factory_new, joined, esp_err_to_name(err_status));

#if ZB_SW8_NETLED_ENABLE
        if (joined) {
            zb_sw8_netled_set_state(ZB_SW8_NETLED_JOINED, "boot: joined");
        } else if (factory_new) {
            zb_sw8_netled_set_state(ZB_SW8_NETLED_FACTORY_NEW, "boot: factory new");
        } else {
            zb_sw8_netled_set_state(ZB_SW8_NETLED_JOINING, "boot: not joined");
        }
#endif

        // Recovery policy:
        //  - If we are factory-new: always try network steering (join) and retry.
        //  - If we are NOT factory-new but also NOT joined (e.g., power-loss during
        //    commissioning or the coordinator forgot us): try steering anyway.
        //
        // This avoids the “factory_new=0 joined=0 status=ESP_FAIL” dead-end where
        // the stack will never join again unless the application explicitly starts
        // commissioning.
        if (!joined) {
            // Enable background recovery while not joined.
            s_enable_steering_retry = true;

            if (!factory_new) {
                // Previously joined: allow time for an automatic rejoin first.
                const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
                if (s_rejoin_grace_until_ms == 0) {
                    s_rejoin_grace_until_ms = now_ms + REJOIN_GRACE_MS;
                }
                ESP_LOGW(TAG,
                         "Not joined (factory_new=0). Waiting %u ms for automatic rejoin before network steering. "
                         "If you moved to a new hub/account, put the hub into pairing mode and/or factory-reset this device.",
                         (unsigned)REJOIN_GRACE_MS);

                // Do not force an immediate steering attempt; zb_sw8_maybe_retry_steering()
                // will start steering automatically after the grace window expires.
                s_last_steer_ms = now_ms;
            } else {
                // Factory new: join requires network steering and the hub must be in pairing mode.
                s_rejoin_grace_until_ms = 0;
                if (err_status != ESP_OK) {
                    ESP_LOGW(TAG, "Startup failed (status=%s); attempting network steering", esp_err_to_name(err_status));
                }
                s_last_steer_ms = 0; // force immediate attempt
                ESP_LOGI(TAG, "BDB: starting network steering");
                zb_sw8_maybe_retry_steering();
            }
        } else {
            // Joined: no need to keep steering in the background.
            s_enable_steering_retry = false;
            s_rejoin_grace_until_ms = 0;
            ESP_LOGI(TAG, "BDB: already joined; normal operation");
            // No forced software reset / retry logic here.
        }
        break;
    }

    case ESP_ZB_BDB_SIGNAL_STEERING:
        // Result of "network steering" commissioning. We MUST stop the retry loop
        // on success; otherwise repeated steering attempts can destabilize the link.
        if (err_status == ESP_OK) {
            ESP_LOGI(TAG, "BDB: network steering success; joined=%d", esp_zb_bdb_dev_joined() ? 1 : 0);
            s_enable_steering_retry = false;
            s_rejoin_grace_until_ms = 0;
#if ZB_SW8_NETLED_ENABLE
            zb_sw8_netled_set_state(ZB_SW8_NETLED_JOINED, "steering: ok");
#endif
            // No forced software reset / retry logic here.
        } else {
            ESP_LOGW(TAG, "BDB: network steering failed (%s); will retry", esp_err_to_name(err_status));
            s_enable_steering_retry = true;
#if ZB_SW8_NETLED_ENABLE
            if (esp_zb_bdb_is_factory_new()) {
                zb_sw8_netled_set_state(ZB_SW8_NETLED_FACTORY_NEW, "steering: fail" );
            } else {
                zb_sw8_netled_set_state(ZB_SW8_NETLED_JOINING, "steering: fail" );
            }
#endif
            zb_sw8_maybe_retry_steering();
        }
        break;

    case ESP_ZB_ZDO_SIGNAL_LEAVE:
        ESP_LOGW(TAG, "ZDO: leave indication (%s)", esp_err_to_name(err_status));
#if ZB_SW8_NETLED_ENABLE
        zb_sw8_netled_set_state(ZB_SW8_NETLED_LEFT, "leave");
#endif
        // After leave, device is effectively not joined.
        s_enable_steering_retry = true;
        zb_sw8_maybe_retry_steering();
        break;

    default:
        ESP_LOGD(TAG, "Zigbee signal %d status %s", (int)sig_type, esp_err_to_name(err_status));
        break;
    }
}

static void zigbee_task(void *pvParameters)
{
    (void)pvParameters;

    // Platform configuration (native radio, no host).
    // NOTE:
    //  - Recent esp-zigbee-lib releases may not provide the convenience macros
    //    ESP_ZB_DEFAULT_RADIO_CONFIG(), ESP_ZB_DEFAULT_HOST_CONFIG(), or
    //    ESP_ZB_ZED_CONFIG() used by older examples.
    //  - Prefer explicit, brace-safe initializers to avoid -Wmissing-braces.
    esp_zb_platform_config_t platform_cfg = {
        .radio_config = {
            .radio_mode = ZB_RADIO_MODE_NATIVE,
            .radio_uart_config = { 0 },
        },
        .host_config = {
            .host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE,
            .host_uart_config = { 0 },
        },
    };
    ESP_ERROR_CHECK(esp_zb_platform_config(&platform_cfg));

    // Zigbee device role: End Device by default.
    esp_zb_cfg_t zb_cfg = {
        .esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
        .install_code_policy = false,
        .nwk_cfg.zed_cfg = {
            .ed_timeout = ESP_ZB_ED_AGING_TIMEOUT_64MIN,
            .keep_alive = 3000U, /* milliseconds */
        },
    };

    // esp_zb_init() returns void in esp-zigbee-lib; do not wrap with ESP_ERROR_CHECK.
    esp_zb_init(&zb_cfg);

    // Optional local factory reset (disabled by default; see macros above).
#if ZB_SW8_ENABLE_LOCAL_FACTORY_RESET
    if (zb_sw8_boot_held_ms(ZB_SW8_FACTORY_RESET_HOLD_MS)) {
        ESP_LOGW(TAG, "Factory reset button held for %u ms -> Zigbee factory reset (erases zb_storage and restarts)",
                 (unsigned)ZB_SW8_FACTORY_RESET_HOLD_MS);
        esp_zb_factory_reset();
        // esp_zb_factory_reset() restarts the chip; keep task alive just in case.
        while (true) {
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
#endif

#if ZB_SW8_ERASE_NVRAM_AT_START
    ESP_LOGW(TAG, "Erasing Zigbee NVRAM (zb_storage) at boot (dev mode)");
    esp_zb_nvram_erase_at_start(true);
#endif

    // Power-loss robustness:
    // Bump the outgoing NWK frame counter in a monotonic way across boots.
    // This avoids a common failure mode where the coordinator rejects frames
    // after an abrupt power cut because the device's outgoing frame counter
    // rolled back.
    zb_sw8_bump_nwk_frame_counter();

    zb_sw8_prepare_basic_strings();

    // Create ONE Zigbee endpoint.
    // SmartThings creates one Device per Zigbee endpoint; if we expose EP1..EP8
    // it will create 8 separate devices. We want exactly one device with 8 UI
    // buttons handled by the Edge driver.
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    {
        const uint8_t ep = ZB_SW8_CONTROL_ENDPOINT;
        esp_zb_on_off_light_cfg_t light_cfg = ESP_ZB_DEFAULT_ON_OFF_LIGHT_CONFIG();
        // Note: this HA cluster list includes Scenes server (cluster 0x0005), which
        // we use to carry the "button index" via Scene ID 1..8.
        esp_zb_cluster_list_t *cluster_list = esp_zb_on_off_light_clusters_create(&light_cfg);

        esp_zb_endpoint_config_t ep_cfg = {
            .endpoint = ep,
            .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
            .app_device_id = ESP_ZB_HA_ON_OFF_LIGHT_DEVICE_ID,
            .app_device_version = 1,
        };
        ESP_ERROR_CHECK(esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_cfg));
    }

    // Add Basic.ManufacturerName and Basic.ModelIdentifier attributes BEFORE registering
    // the device, so the coordinator can read them during interview and driver
    // fingerprinting.
    zb_sw8_add_basic_fingerprint(ep_list, ZB_SW8_CONTROL_ENDPOINT);

    ESP_ERROR_CHECK(esp_zb_device_register(ep_list));

    esp_zb_core_action_handler_register(zb_action_handler);

    esp_zb_set_primary_network_channel_set(PRIMARY_CHANNEL_MASK);

    ESP_LOGI(TAG, "Starting Zigbee...");

    // IMPORTANT:
    // Do NOT start BDB commissioning from here.
    // The Zigbee stack is not fully ready yet and calling BDB APIs at this point
    // may trigger ZDO assertions (observed at zdo/zdo_app.c:1125).
    //
    // Use the standard pattern:
    //  - esp_zb_start(false)
    //  - wait for ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP in esp_zb_app_signal_handler()
    //  - then call esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION)
    ESP_ERROR_CHECK(esp_zb_start(false));

    while (true) {
        esp_zb_stack_main_loop_iteration();
        zb_sw8_maybe_retry_steering();
    }
}

void zb_switch8_start(void)
{
    // NVS is required by Zigbee stack (network parameters, keys, etc.).
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(ret);
    }

    // Reset diagnostics (helps when the device unexpectedly reboots after a command).
    const esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGW(TAG, "Reset reason: %d (%s)", (int)rr, zb_sw8_reset_reason_str(rr));
    if (s_last_evt_magic == 0x53573838u) { // 'SW88'
        ESP_LOGW(TAG,
                 "Previous reset context: last_evt_uptime=%u ms src=%u ep=%u group=%u scene=%u",
                 (unsigned)s_last_evt_uptime_ms,
                 (unsigned)s_last_evt_src,
                 (unsigned)s_last_evt_ep,
                 (unsigned)s_last_evt_group,
                 (unsigned)s_last_evt_scene);
    }

    // Debug SAFE MODE: hold BOOT at power-on to prevent any external output pulses.
    if (zb_sw8_gpio_held_low_ms(ZB_SW8_SAFE_MODE_BTN_GPIO, ZB_SW8_SAFE_MODE_HOLD_MS)) {
        s_outputs_enabled = false;
        ESP_LOGW(TAG,
                 "SAFE MODE enabled: outputs disabled (BOOT held %ums). Zigbee will run, LED will indicate commands.",
                 (unsigned)ZB_SW8_SAFE_MODE_HOLD_MS);
    }

    gpio_outputs_init();
    zb_sw8_led_init();

#if ZB_SW8_BOOT_PULSE_TEST
    // One-time boot pulse sweep for scope verification (can be disabled at compile time).
    zb_sw8_boot_pulse_test();
#endif

#if ZB_SW8_LED_BOOT_BLINK
    // Start a short LED blink to validate GPIO13/LED wiring.
    // Runs independently of Zigbee so you can see it even before joining.
    xTaskCreate(zb_sw8_led_boot_blink_task, "led_blink", 2048, NULL, 1, NULL);
#endif

	#if ZB_SW8_COLD_BOOT_START_DELAY_ENABLE
	    // On some boards/power setups, a small delay on cold boot improves rejoin reliability.
	    if (rr == ESP_RST_POWERON || rr == ESP_RST_BROWNOUT) {
	        ESP_LOGW(TAG, "Cold-boot delay: waiting %u ms before starting Zigbee (reset=%s)",
	                 (unsigned)ZB_SW8_COLD_BOOT_START_DELAY_MS, zb_sw8_reset_reason_str(rr));
	        vTaskDelay(pdMS_TO_TICKS(ZB_SW8_COLD_BOOT_START_DELAY_MS));
	    }
	#endif

    xTaskCreate(zigbee_task, "zigbee_task", 8192, NULL, 5, NULL);
}
