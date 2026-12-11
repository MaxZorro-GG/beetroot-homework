/*
 * mini2 — Мініпроєкт модуля 2: Світлофор за ПДР України (ESP32-S3, ESP-IDF).
 * Основа: код із заняття 02_Traffic_FSM / 03_Traffic_Button, перенесений
 * з Arduino на ESP-IDF: стан -> guard -> перехід -> entry action.
 * Звичайний цикл:
 *   GREEN -> GREEN_BLINK -> YELLOW -> RED -> RED_YELLOW -> GREEN -> ...
 * Особливий режим YELLOW_BLINK (нерегульоване перехрестя):
 *   натискання кнопки з будь-якого стану вмикає його,
 *   повторне натискання повертає у RED (безпечний вихід — рух заборонено).
 * LED активні HIGH.
 * Версія для wokwi.com (sketch.ino): той самий автомат на драйверах ESP-IDF,
 * app_main замінено на setup()/loop(), лог через Serial.
 */
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_err.h"

// ---------- Піни (як на занятті) ----------
#define RED_LED             GPIO_NUM_16
#define GREEN_LED           GPIO_NUM_15
#define YELLOW_LED          GPIO_NUM_4
#define BUTTON_PIN          GPIO_NUM_21     // Кнопка між GPIO21 та GND.

// ---------- Рівні ----------
#define LED_ON              1U
#define LED_OFF             0U
#define BUTTON_LEVEL_PRESSED 0              // Внутрішня підтяжка: натиснута = 0.

// ---------- Тривалості станів, мс ----------
#define GREEN_MS            5000U
#define YELLOW_MS           2000U
#define RED_MS              5000U
#define RED_YELLOW_MS       2000U

// ---------- Миготіння ----------
#define GREEN_BLINK_HALF_MS  500U           // Півперіод миготіння зеленого.
#define YELLOW_BLINK_HALF_MS 500U           // Півперіод миготіння жовтого.
#define GREEN_BLINK_COUNT    3U             // Кількість миготінь зеленого.
#define BLINK_PHASES         2U             // Увімкнено + вимкнено = одне миготіння.
#define GREEN_BLINK_MS       (GREEN_BLINK_COUNT * BLINK_PHASES * GREEN_BLINK_HALF_MS)

// ---------- Кнопка та цикл ----------
#define DEBOUNCE_MS         30U
#define LOOP_STEP_MS        10U             // Крок головного циклу.
#define US_PER_MS           1000
#define SERIAL_BAUD         115200U


typedef enum {
    STATE_GREEN = 0,
    STATE_GREEN_BLINK,
    STATE_YELLOW,
    STATE_RED,
    STATE_RED_YELLOW,
    STATE_YELLOW_BLINK
} state_t;

static state_t current_state = STATE_GREEN;  // Автомат пам'ятає поточний режим.
static uint32_t state_entered_at = 0U;       // Час ПОЧАТКУ поточного стану, мс.

// Аналог millis(): час від старту в мілісекундах.
static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / US_PER_MS);
}

// ---------- Кнопка з антидребезгом (як клас Button із заняття 03) ----------
typedef struct {
    bool last_raw;
    bool stable_pressed;
    uint32_t changed_at;
} button_t;

static button_t button = { false, false, 0U };

// true лише в момент СТАБІЛЬНОГО натискання.
static bool button_pressed_event(button_t *btn, uint32_t now)
{
    const bool raw_pressed = (gpio_get_level(BUTTON_PIN) == BUTTON_LEVEL_PRESSED);
    if (raw_pressed != btn->last_raw) {
        btn->last_raw = raw_pressed;
        btn->changed_at = now;               // Починається перевірка нового рівня.
    }
    if ((now - btn->changed_at >= DEBOUNCE_MS) && (raw_pressed != btn->stable_pressed)) {
        btn->stable_pressed = raw_pressed;   // Підтверджена зміна рівня.
        return btn->stable_pressed;
    }
    return false;
}

// Назва стану для логу.
static const char *state_name(state_t state)
{
    switch (state) {
        case STATE_GREEN:        return "Зелений";
        case STATE_GREEN_BLINK:  return "Зелений миготливий";
        case STATE_YELLOW:       return "Жовтий";
        case STATE_RED:          return "Червоний";
        case STATE_RED_YELLOW:   return "Червоний + жовтий";
        case STATE_YELLOW_BLINK: return "Жовтий миготливий";
    }
    return "?";
}

// Виходи визначаються лише станом (Moore-підхід).
// Для миготливих станів LED вмикається — це початок миготіння.
static void apply_outputs(state_t state)
{
    const uint32_t red = (state == STATE_RED || state == STATE_RED_YELLOW) ? LED_ON : LED_OFF;
    const uint32_t yellow = (state == STATE_YELLOW || state == STATE_RED_YELLOW ||
                             state == STATE_YELLOW_BLINK) ? LED_ON : LED_OFF;
    const uint32_t green = (state == STATE_GREEN || state == STATE_GREEN_BLINK) ? LED_ON : LED_OFF;
    ESP_ERROR_CHECK(gpio_set_level(RED_LED, red));
    ESP_ERROR_CHECK(gpio_set_level(YELLOW_LED, yellow));
    ESP_ERROR_CHECK(gpio_set_level(GREEN_LED, green));
}

// Миготіння без блокування: фаза залежить від часу від входу в стан.
static void update_blink(uint32_t now)
{
    const uint32_t elapsed = now - state_entered_at;
    if (current_state == STATE_GREEN_BLINK) {
        const bool on = ((elapsed / GREEN_BLINK_HALF_MS) % BLINK_PHASES) == 0U;
        ESP_ERROR_CHECK(gpio_set_level(GREEN_LED, on ? LED_ON : LED_OFF));
    } else if (current_state == STATE_YELLOW_BLINK) {
        const bool on = ((elapsed / YELLOW_BLINK_HALF_MS) % BLINK_PHASES) == 0U;
        ESP_ERROR_CHECK(gpio_set_level(YELLOW_LED, on ? LED_ON : LED_OFF));
    }
}

// Тривалість — властивість стану. YELLOW_BLINK обмеження не має.
static uint32_t duration_for(state_t state)
{
    switch (state) {
        case STATE_GREEN:        return GREEN_MS;
        case STATE_GREEN_BLINK:  return GREEN_BLINK_MS;
        case STATE_YELLOW:       return YELLOW_MS;
        case STATE_RED:          return RED_MS;
        case STATE_RED_YELLOW:   return RED_YELLOW_MS;
        case STATE_YELLOW_BLINK: return 0U;
    }
    return GREEN_MS;
}

// Граф станів за ПДР.
static state_t next_state(state_t state)
{
    switch (state) {
        case STATE_GREEN:        return STATE_GREEN_BLINK;
        case STATE_GREEN_BLINK:  return STATE_YELLOW;
        case STATE_YELLOW:       return STATE_RED;
        case STATE_RED:          return STATE_RED_YELLOW;
        case STATE_RED_YELLOW:   return STATE_GREEN;
        case STATE_YELLOW_BLINK: return STATE_YELLOW_BLINK;
    }
    return STATE_GREEN;
}

// ЄДИНЕ місце переходу. ENTRY ACTION: стан, час входу, виходи, лог.
static void change_state(state_t next, uint32_t now)
{
    current_state = next;
    state_entered_at = now;
    apply_outputs(current_state);
    Serial.printf("Стан: %s\n", state_name(current_state));
}

static void gpio_init_all(void)
{
    gpio_config_t led_conf = {
        .pin_bit_mask = (1ULL << RED_LED) | (1ULL << YELLOW_LED) | (1ULL << GREEN_LED),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&led_conf));

    gpio_config_t btn_conf = {
        .pin_bit_mask = (1ULL << BUTTON_PIN),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,    // Аналог INPUT_PULLUP.
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_conf));
}

void setup()
{
    Serial.begin(SERIAL_BAUD);
    gpio_init_all();
    Serial.println("Світлофор mini2: старт, звичайний цикл");
    change_state(STATE_GREEN, now_ms());     // Стартовий стан теж застосовуємо до LED.
}

void loop()
{
    const uint32_t now = now_ms();

    // EVENT: кнопка перемикає режим з будь-якого стану.
    if (button_pressed_event(&button, now)) {
        if (current_state == STATE_YELLOW_BLINK) {
            Serial.println("Кнопка: повернення у звичайний режим");
            change_state(STATE_RED, now);         // Вихід у червоний: спершу забороняємо рух.
        } else {
            Serial.println("Кнопка: перехід у режим миготливого жовтого");
            change_state(STATE_YELLOW_BLINK, now);
        }
    } else if ((current_state != STATE_YELLOW_BLINK) &&
               (now - state_entered_at >= duration_for(current_state))) {
        // GUARD: час поточного стану завершився.
        change_state(next_state(current_state), now);
    } else {
        update_blink(now);
    }

    delay(LOOP_STEP_MS);
}
