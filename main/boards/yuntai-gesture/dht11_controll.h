#ifndef DHT11_CONTROLL_H
#define DHT11_CONTROLL_H

#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DHT11_CONTROLL_GPIO GPIO_NUM_18

#define DHT11_HUMIDITY_MIN_PERCENT 20.0f
#define DHT11_HUMIDITY_MAX_PERCENT 95.0f
#define DHT11_HUMIDITY_ERROR_PERCENT 5.0f

#define DHT11_TEMP_MIN_C 0.0f
#define DHT11_TEMP_MAX_C 50.0f
#define DHT11_TEMP_ERROR_C 2.0f

esp_err_t dht11_controll_init(void);
esp_err_t dht11_controll_get_value(float* temperature, float* humidity);

#ifdef __cplusplus
}
#endif

#endif
