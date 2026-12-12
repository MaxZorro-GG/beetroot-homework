/*
 * debounce-gpio21 — тест антидребезгу кнопки за лічильником (ESP32-S3, ESP-IDF).
 * Підключення:
 *   кнопка — між GPIO21 та GND (внутрішня підтяжка ввімкнена, натиснута = 0);
 *   LED — анод на GPIO16, катод через 330 Ом на GND (активний HIGH).
 * Робота:
 *   1) переривання GPIO на будь-який фронт GPIO21 рахує "сирі" фронти (з дребезгом);
 *   2) esp_timer раз на 1 мс викликає debounce_update() та ловить фронт натискання;
 *   3) app_main на кожне чисте натискання перемикає LED і виводить лог.
 */
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"

// ---------- Піни ----------
#define BUTTON_PIN              GPIO_NUM_21
#define LED_PIN                 GPIO_NUM_16

// ---------- Рівні ----------
#define BUTTON_LEVEL_PRESSED    0U
#define BUTTON_LEVEL_RELEASED   1U
#define LED_ON                  1U
#define LED_OFF                 0U
#define EVENT_SET               1U
#define EVENT_CLEAR             0U

// ---------- Антидребезг та таймінг ----------
#define DEBOUNCE_TICKS          20U     // Кількість однакових відліків підряд для зміни стану.
#define SAMPLE_PERIOD_MS        1U      // Період опитування кнопки.
#define US_PER_MS               1000U
#define SAMPLE_PERIOD_US        ((uint64_t)SAMPLE_PERIOD_MS * US_PER_MS)
#define LOOP_STEP_MS            10U     // Крок головного циклу.
#define COUNTER_START           0U

// ---------- Переривання ----------
#define ISR_SERVICE_FLAGS       0       // Без спеціальних прапорців для gpio_install_isr_service.

static const char *TAG = "debounce";

// ---------- Модуль антидребезгу ----------
typedef struct {
    uint8_t  stable;    // Підтверджений стан кнопки.
    uint16_t counter;   // Скільки відліків підряд raw != stable.
} debounce_t;

static void debounce_init(debounce_t *d, uint8_t initial)
{
    d->stable  = initial;
    d->counter = COUNTER_START;
}

static uint8_t debounce_update(debounce_t *d, uint8_t raw)
{
    if (raw == d->stable) {
        d->counter = COUNTER_START;         // Сигнал повернувся: скидання лічильника.
    } else {
        d->counter++;
        if (d->counter >= DEBOUNCE_TICKS) {
            d->stable  = raw;               // Нове значення протрималося потрібний час.
            d->counter = COUNTER_START;
        }
    }
    return d->stable;
}

// ---------- Спільні дані ----------
static debounce_t               btn;                            // Використовує лише колбек esp_timer.
static volatile uint32_t        clean_press_count = COUNTER_START;
static volatile uint8_t         press_event       = EVENT_CLEAR;
static volatile uint32_t        raw_edge_count    = COUNTER_START;
static portMUX_TYPE             data_lock         = portMUX_INITIALIZER_UNLOCKED;

// Колбек esp_timer (виконується в задачі esp_timer, не в ISR).
static void sample_timer_cb(void *arg)
{
    (void)arg;
    uint8_t prev = btn.stable;
    uint8_t now  = debounce_update(&btn, (uint8_t)gpio_get_level(BUTTON_PIN));

    if ((prev == BUTTON_LEVEL_RELEASED) && (now == BUTTON_LEVEL_PRESSED)) {
        portENTER_CRITICAL(&data_lock);
        clean_press_count++;
        press_event = EVENT_SET;
        portEXIT_CRITICAL(&data_lock);
    }
}

// Обробник переривання GPIO: рахує кожен "сирий" фронт на кнопці.
static void IRAM_ATTR button_isr_handler(void *arg)
{
    (void)arg;
    portENTER_CRITICAL_ISR(&data_lock);
    raw_edge_count++;
    portEXIT_CRITICAL_ISR(&data_lock);
}

static void gpio_setup(void)
{
    const gpio_config_t button_cfg = {
        .pin_bit_mask = 1ULL << BUTTON_PIN,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&button_cfg));

    const gpio_config_t led_cfg = {
        .pin_bit_mask = 1ULL << LED_PIN,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_cfg));
    ESP_ERROR_CHECK(gpio_set_level(LED_PIN, LED_OFF));

    ESP_ERROR_CHECK(gpio_install_isr_service(ISR_SERVICE_FLAGS));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BUTTON_PIN, button_isr_handler, NULL));
}

static void timer_setup(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback        = sample_timer_cb,
        .arg             = NULL,
        .dispatch_method = ESP_TIMER_TASK,
        .name            = "debounce_sample",
    };
    esp_timer_handle_t timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, SAMPLE_PERIOD_US));
}

void app_main(void)
{
    uint8_t  led_state          = LED_OFF;
    uint32_t raw_at_last_press  = COUNTER_START;

    gpio_setup();
    debounce_init(&btn, (uint8_t)gpio_get_level(BUTTON_PIN));
    timer_setup();

    ESP_LOGI(TAG, "Старт: кнопка GPIO%d, LED GPIO%d, антидребезг %u мс",
             BUTTON_PIN, LED_PIN, (unsigned)DEBOUNCE_TICKS * SAMPLE_PERIOD_MS);

    while (1) {
        uint8_t  event = EVENT_CLEAR;
        uint32_t clean = COUNTER_START;
        uint32_t raw_total = COUNTER_START;

        portENTER_CRITICAL(&data_lock);
        if (press_event == EVENT_SET) {
            event = EVENT_SET;
            press_event = EVENT_CLEAR;
            clean = clean_press_count;
            raw_total = raw_edge_count;
        }
        portEXIT_CRITICAL(&data_lock);

        if (event == EVENT_SET) {
            uint32_t raw_since = raw_total - raw_at_last_press;
            raw_at_last_press = raw_total;

            led_state = (led_state == LED_ON) ? LED_OFF : LED_ON;
            ESP_ERROR_CHECK(gpio_set_level(LED_PIN, led_state));

            ESP_LOGI(TAG, "Чисте натискання #%lu | сирих фронтів з минулого натискання: %lu | усього сирих фронтів: %lu | LED %s",
                     (unsigned long)clean, (unsigned long)raw_since,
                     (unsigned long)raw_total, (led_state == LED_ON) ? "ON" : "OFF");
        }

        vTaskDelay(pdMS_TO_TICKS(LOOP_STEP_MS));
    }
}
