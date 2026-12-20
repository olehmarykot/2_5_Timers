#include <stdbool.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "esp_system.h"

#define LED_GPIO             GPIO_NUM_4
#define PERIOD_SEC           60ULL
#define LED_ON_SEC           15ULL
#define US_PER_SEC           1000000ULL
#define PERIOD_US            (PERIOD_SEC * US_PER_SEC)
#define LED_ON_US            (LED_ON_SEC * US_PER_SEC)
#define WDT_CHECK_US         US_PER_SEC
#define EDGE_GRACE_US        (2ULL * US_PER_SEC)
#define WDT_TEST_NO_FEED     0

_Static_assert(LED_ON_SEC > 0 && LED_ON_SEC < PERIOD_SEC,
               "Invalid LED timing");

static const char *TAG = "LED_TIMER";
static esp_timer_handle_t period_timer;
static esp_timer_handle_t off_timer;
static esp_timer_handle_t health_timer;
static esp_task_wdt_user_handle_t wdt_user;
static bool led_on;
static bool health_failed;
static int64_t last_on_us;
static int64_t next_on_us;

/* All runtime callbacks execute in the same esp_timer task. */
static void led_off_callback(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, 0));
    led_on = false;
    ESP_LOGI(TAG, "LED OFF");
}

static void led_on_callback(void *arg)
{
    (void)arg;
    if (health_failed || led_on || esp_timer_is_active(off_timer)) {
        ESP_LOGW(TAG, "Duplicate LED start ignored");
        return;
    }

    last_on_us = esp_timer_get_time();
    ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, 1));
    led_on = true;
    ESP_ERROR_CHECK(esp_timer_start_once(off_timer, LED_ON_US));
    next_on_us = last_on_us + (int64_t)PERIOD_US;
    ESP_LOGI(TAG, "LED ON");
}

/* Feed only while the timer state and transition deadlines are valid. */
static void health_callback(void *arg)
{
    (void)arg;
    const int64_t now = esp_timer_get_time();
    const bool off_active = esp_timer_is_active(off_timer);
    const bool healthy = !health_failed && esp_timer_is_active(period_timer) &&
        (led_on == off_active) &&
        (now <= next_on_us + (int64_t)EDGE_GRACE_US) &&
        (!led_on || now <= last_on_us + (int64_t)(LED_ON_US + EDGE_GRACE_US));

    if (!healthy) {
        health_failed = true;
        ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, 0));
        ESP_LOGE(TAG, "Timer health failure; watchdog not fed");
        return;
    }

#if WDT_TEST_NO_FEED
    return;
#else
    ESP_ERROR_CHECK(esp_task_wdt_reset_user(wdt_user));
#endif
}

void app_main(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_set_level(LED_GPIO, 0));
    ESP_LOGI(TAG, "Reset reason: %d", (int)esp_reset_reason());

    const esp_timer_create_args_t off_args = {
        .callback = led_off_callback,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "led_off"
    };
    const esp_timer_create_args_t period_args = {
        .callback = led_on_callback,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "led_period",
        .skip_unhandled_events = true
    };
    const esp_timer_create_args_t health_args = {
        .callback = health_callback,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "led_health",
        .skip_unhandled_events = true
    };

    ESP_ERROR_CHECK(esp_timer_create(&off_args, &off_timer));
    ESP_ERROR_CHECK(esp_timer_create(&period_args, &period_timer));
    ESP_ERROR_CHECK(esp_timer_create(&health_args, &health_timer));
    ESP_ERROR_CHECK(esp_task_wdt_add_user("led_timer_health", &wdt_user));

    ESP_ERROR_CHECK(esp_timer_start_periodic(period_timer, PERIOD_US));
    led_on_callback(NULL); /* First cycle starts immediately. */
    ESP_ERROR_CHECK(esp_timer_start_periodic(health_timer, WDT_CHECK_US));
    ESP_LOGI(TAG, "Timers and watchdog initialized");
    /* app_main returns; no application loop or custom task. */
}
