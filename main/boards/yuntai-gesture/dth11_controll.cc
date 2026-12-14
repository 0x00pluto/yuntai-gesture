#include "dht11_controll.h"

#include <cstring>

#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "DHT11_CONTROLL"

/* ───────────────────────── DHT11 timing ───────────────────────── */

static constexpr uint32_t DHT11_START_LOW_MS = 20;          // 主机拉低 >= 18ms
static constexpr uint32_t DHT11_IDLE_TIMEOUT_US = 1000;     // 等待总线空闲(高电平)
static constexpr uint32_t DHT11_RESPONSE_TIMEOUT_US = 200;  // 等待 DHT11 响应(释放后 20~40us)
static constexpr uint32_t DHT11_PHASE_TIMEOUT_US = 150;     // 80us 低/高 的最大等待
static constexpr uint32_t DHT11_BIT_LOW_TIMEOUT_US = 100;   // 每位起始低电平 ~50us
static constexpr uint32_t DHT11_BIT_HIGH_TIMEOUT_US = 150;  // 每位高电平 26~28us / 70us
static constexpr uint32_t DHT11_BIT_ONE_THRESHOLD_US = 40;  // >40us 判为 1

/* 两次读取的最小间隔，DHT11 采样周期 >= 1s */
static constexpr int64_t DHT11_MIN_INTERVAL_US = 1500 * 1000;
static constexpr int DHT11_MAX_ATTEMPTS = 3;
static constexpr uint32_t DHT11_RETRY_DELAY_MS = 1100;

/* ───────────────────────── DHT11 data ───────────────────────── */

static constexpr uint8_t DHT11_DATA_LENGTH = 5;
static constexpr uint8_t DHT11_BIT_LENGTH = 40;

/* 失败发生在哪一步，方便定位是接线问题还是时序问题 */
enum Dht11Step {
    STEP_NONE = 0,
    STEP_IDLE,         // 总线空闲时不是高电平 (短路到GND / 没上拉)
    STEP_RESP_LOW,     // 释放总线后，DHT11 没有拉低 (无响应: 接线/供电/GPIO号/上拉)
    STEP_RESP_HIGH,    // 响应的 80us 低电平没有结束
    STEP_RESP_END,     // 响应的 80us 高电平没有结束
    STEP_BIT_LOW,      // 某一位的 50us 起始低电平没有结束
    STEP_BIT_HIGH,     // 某一位的高电平没有结束
};

static const char* step_name(Dht11Step step) {
    switch (step) {
        case STEP_IDLE:
            return "bus not idle-high";
        case STEP_RESP_LOW:
            return "no response (sensor did not pull low)";
        case STEP_RESP_HIGH:
            return "response low phase stuck";
        case STEP_RESP_END:
            return "response high phase stuck";
        case STEP_BIT_LOW:
            return "bit low phase stuck";
        case STEP_BIT_HIGH:
            return "bit high phase stuck";
        default:
            return "none";
    }
}

static gpio_num_t s_gpio = DHT11_CONTROLL_GPIO;
static bool s_inited = false;
static portMUX_TYPE s_dht11_mux = portMUX_INITIALIZER_UNLOCKED;

/* 缓存上一次成功的数据 */
static bool s_has_cache = false;
static float s_cache_temp = 0.0f;
static float s_cache_hum = 0.0f;
static int64_t s_last_read_us = 0;

/* ───────────────────────── gpio helper ───────────────────────── */

/**
 * 等待总线变为 level，使用真实时间(esp_timer)计时。
 * elapsed_us 不为空时返回等待所花的时间。
 */
static inline esp_err_t wait_level(int level, uint32_t timeout_us, uint32_t* elapsed_us = nullptr) {
    const int64_t start = esp_timer_get_time();

    while (gpio_get_level(s_gpio) != level) {
        if (esp_timer_get_time() - start >= static_cast<int64_t>(timeout_us)) {
            return ESP_ERR_TIMEOUT;
        }
    }

    if (elapsed_us != nullptr) {
        *elapsed_us = static_cast<uint32_t>(esp_timer_get_time() - start);
    }

    return ESP_OK;
}

static uint8_t calc_checksum(const uint8_t* data) {
    if (data == nullptr) {
        return 0;
    }

    return static_cast<uint8_t>(data[0] + data[1] + data[2] + data[3]);
}

/* ───────────────────────── init ───────────────────────── */

esp_err_t dht11_controll_init(void) {
    gpio_config_t io_config = {};
    io_config.pin_bit_mask = 1ULL << s_gpio;
    /* 全程使用开漏输入输出：输出1 = 释放总线，同时可以直接读电平，避免切换方向的时序问题 */
    io_config.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    io_config.pull_up_en = GPIO_PULLUP_ENABLE;
    io_config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_config.intr_type = GPIO_INTR_DISABLE;

    esp_err_t ret = gpio_config(&io_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    gpio_set_level(s_gpio, 1);

    s_has_cache = false;
    s_last_read_us = esp_timer_get_time();
    s_inited = true;

    ESP_LOGI(TAG, "init ok, gpio=%d", static_cast<int>(s_gpio));

    /* DHT11 上电后需要约 1s 才稳定 */
    return ESP_OK;
}

/* ───────────────────────── single read ───────────────────────── */

static esp_err_t dht11_read_once(uint8_t* data, Dht11Step* fail_step, int* fail_bit) {
    *fail_step = STEP_NONE;
    *fail_bit = -1;

    std::memset(data, 0, DHT11_DATA_LENGTH);

    /* 1. 确认总线空闲为高 */
    gpio_set_level(s_gpio, 1);
    if (wait_level(1, DHT11_IDLE_TIMEOUT_US) != ESP_OK) {
        *fail_step = STEP_IDLE;
        return ESP_ERR_TIMEOUT;
    }

    /* 2. 起始信号：拉低 >= 18ms */
    gpio_set_level(s_gpio, 0);
    vTaskDelay(pdMS_TO_TICKS(DHT11_START_LOW_MS));

    esp_err_t ret = ESP_OK;

    /* 3. 进入临界区，释放总线并读取 (释放后立即开始监测，不再延时) */
    taskENTER_CRITICAL(&s_dht11_mux);

    gpio_set_level(s_gpio, 1);  // 释放总线，由上拉拉高

    /* 响应: 低 80us -> 高 80us -> 低(第一位开始) */
    ret = wait_level(0, DHT11_RESPONSE_TIMEOUT_US);
    if (ret != ESP_OK) {
        *fail_step = STEP_RESP_LOW;
        goto out;
    }

    ret = wait_level(1, DHT11_PHASE_TIMEOUT_US);
    if (ret != ESP_OK) {
        *fail_step = STEP_RESP_HIGH;
        goto out;
    }

    ret = wait_level(0, DHT11_PHASE_TIMEOUT_US);
    if (ret != ESP_OK) {
        *fail_step = STEP_RESP_END;
        goto out;
    }

    /* 40 位数据: 每位 = 50us 低 + (26~28us 高 = 0 | 70us 高 = 1) */
    for (uint8_t i = 0; i < DHT11_BIT_LENGTH; i++) {
        uint32_t high_us = 0;

        ret = wait_level(1, DHT11_BIT_LOW_TIMEOUT_US);
        if (ret != ESP_OK) {
            *fail_step = STEP_BIT_LOW;
            *fail_bit = i;
            goto out;
        }

        ret = wait_level(0, DHT11_BIT_HIGH_TIMEOUT_US, &high_us);
        if (ret != ESP_OK) {
            *fail_step = STEP_BIT_HIGH;
            *fail_bit = i;
            goto out;
        }

        data[i / 8] <<= 1;
        if (high_us > DHT11_BIT_ONE_THRESHOLD_US) {
            data[i / 8] |= 0x01;
        }
    }

out:
    taskEXIT_CRITICAL(&s_dht11_mux);

    gpio_set_level(s_gpio, 1);  // 释放总线

    return ret;
}

/* ───────────────────────── read value ───────────────────────── */

esp_err_t dht11_controll_get_value(float* temperature, float* humidity) {
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }

    if (temperature == nullptr || humidity == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 距离上次读取太近，DHT11 来不及采样，直接返回缓存 */
    const int64_t now = esp_timer_get_time();
    if (s_has_cache && (now - s_last_read_us) < DHT11_MIN_INTERVAL_US) {
        *temperature = s_cache_temp;
        *humidity = s_cache_hum;
        ESP_LOGD(TAG, "read too frequent, return cached value");
        return ESP_OK;
    }

    uint8_t data[DHT11_DATA_LENGTH] = {};
    esp_err_t ret = ESP_FAIL;

    for (int attempt = 1; attempt <= DHT11_MAX_ATTEMPTS; attempt++) {
        /* 距离上次访问总线不足 1s 时先等一等 */
        const int64_t since_us = esp_timer_get_time() - s_last_read_us;
        if (since_us < 1100 * 1000) {
            vTaskDelay(pdMS_TO_TICKS((1100 * 1000 - since_us) / 1000 + 1));
        }

        Dht11Step fail_step = STEP_NONE;
        int fail_bit = -1;

        ret = dht11_read_once(data, &fail_step, &fail_bit);
        s_last_read_us = esp_timer_get_time();

        if (ret != ESP_OK) {
            if (fail_bit >= 0) {
                ESP_LOGE(TAG, "attempt %d/%d timeout at [%s], bit=%d, gpio=%d", attempt,
                         DHT11_MAX_ATTEMPTS, step_name(fail_step), fail_bit,
                         static_cast<int>(s_gpio));
            } else {
                ESP_LOGE(TAG, "attempt %d/%d timeout at [%s], gpio=%d", attempt,
                         DHT11_MAX_ATTEMPTS, step_name(fail_step), static_cast<int>(s_gpio));
            }
            continue;
        }

        if (data[4] != calc_checksum(data)) {
            ESP_LOGE(TAG, "attempt %d/%d checksum failed, data=%u,%u,%u,%u,%u", attempt,
                     DHT11_MAX_ATTEMPTS, data[0], data[1], data[2], data[3], data[4]);
            ret = ESP_ERR_INVALID_CRC;
            continue;
        }

        ret = ESP_OK;
        break;
    }

    if (ret != ESP_OK) {
        return ret;
    }

    const float read_humidity = static_cast<float>(data[0]) + static_cast<float>(data[1]) * 0.1f;

    float read_temperature =
        static_cast<float>(data[2]) + static_cast<float>(data[3] & 0x7F) * 0.1f;

    if ((data[3] & 0x80) != 0) {
        read_temperature = -read_temperature;
    }

    if (read_humidity < DHT11_HUMIDITY_MIN_PERCENT || read_humidity > DHT11_HUMIDITY_MAX_PERCENT ||
        read_temperature < DHT11_TEMP_MIN_C || read_temperature > DHT11_TEMP_MAX_C) {
        ESP_LOGW(TAG, "value out of typical range, temp=%.1fC, humidity=%.1f%%", read_temperature,
                 read_humidity);
    }

    s_cache_temp = read_temperature;
    s_cache_hum = read_humidity;
    s_has_cache = true;

    *temperature = read_temperature;
    *humidity = read_humidity;

    return ESP_OK;
}