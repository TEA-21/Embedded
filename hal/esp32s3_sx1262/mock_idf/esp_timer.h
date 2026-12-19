#pragma once

#include <cstdint>

using esp_err_t = int;
static constexpr esp_err_t ESP_OK = 0;
static constexpr esp_err_t ESP_FAIL = -1;

#ifdef __cplusplus
extern "C" {
#endif

int64_t esp_timer_get_time(void);
void mock_esp_timer_set_time_us(int64_t t_us);

#ifdef __cplusplus
}
#endif
