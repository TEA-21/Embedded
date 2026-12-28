#include "runtime_tasks.hpp"

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "driver/uart.h"
#include "esp32_hal.hpp"
#include "esp_attr.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "v2v_engine.hpp"

#include <algorithm>
#include <atomic>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace v2v_esp32 {
namespace {

constexpr uint32_t kSensorStackBytes = 4096U;
constexpr uint32_t kRadioRxStackBytes = 8192U;
constexpr uint32_t kCryptoVerifyStackBytes = 12288U;
constexpr uint32_t kTxAlertStackBytes = 12288U;
constexpr UBaseType_t kVerifyQueueDepth = 8U;
constexpr uint32_t kAlertAutoClearMs = 1500U;
constexpr uint32_t kTxInFlightTimeoutMs = 20U;

static Esp32HalContext g_ctx{};
static v2v::V2VHalOps g_ops{};
static v2v::V2VEngine g_engine{};

// Three independent mutexes — NEVER acquired simultaneously (zero-deadlock invariant).
static StaticSemaphore_t g_engine_mutex_buf{};
static SemaphoreHandle_t g_engine_mutex = nullptr;

static StaticSemaphore_t g_radio_mutex_buf{};
static SemaphoreHandle_t g_radio_mutex = nullptr;

static StaticSemaphore_t g_crypto_mutex_buf{};
static SemaphoreHandle_t g_crypto_mutex = nullptr;

static StaticQueue_t g_verify_queue_buf{};
static uint8_t g_verify_queue_storage[kVerifyQueueDepth * sizeof(v2v::RxHotpathCandidate)]{};
static QueueHandle_t g_verify_queue = nullptr;

// Protected strictly by g_radio_mutex.
static bool g_tx_in_flight = false;
static uint32_t g_tx_start_ms = 0U;

static std::atomic<uint32_t> g_verify_drop_count{0U};

static StaticTask_t g_sensor_tcb{};
static StackType_t g_sensor_stack[kSensorStackBytes];

static StaticTask_t g_rx_tcb{};
static StackType_t g_rx_stack[kRadioRxStackBytes];
static TaskHandle_t g_rx_task_handle = nullptr;

static StaticTask_t g_crypto_tcb{};
static StackType_t g_crypto_stack[kCryptoVerifyStackBytes];

static StaticTask_t g_tx_tcb{};
static StackType_t g_tx_stack[kTxAlertStackBytes];
static TaskHandle_t g_tx_task_handle = nullptr;

inline uint32_t get_now_ms() {
    return static_cast<uint32_t>(esp_timer_get_time() / 1000LL);
}

void IRAM_ATTR dio1_isr_handler(void* /*arg*/) {
    if (!g_rx_task_handle) {
        return;
    }
    BaseType_t hp_woken = pdFALSE;
    vTaskNotifyGiveFromISR(g_rx_task_handle, &hp_woken);
    if (hp_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

void set_alert_outputs(int level) {
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_V2V_BUZZER_GPIO), level);
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_V2V_LED_GPIO), level);
}

void update_alert_pattern(v2v::AlertLevel level, uint32_t now_ms) {
    switch (level) {
    case v2v::AlertLevel::Critical:
        set_alert_outputs(1);
        break;
    case v2v::AlertLevel::Warning:
        set_alert_outputs(static_cast<int>((now_ms / 100U) & 1U));
        break;
    case v2v::AlertLevel::Advisory:
        set_alert_outputs(static_cast<int>((now_ms / 250U) & 1U));
        break;
    case v2v::AlertLevel::None:
    default:
        set_alert_outputs(0);
        break;
    }
}

// Called exclusively by tx_alert_task (single GPIO owner).
void refresh_alert_outputs(uint32_t& prev_alert_count,
                           uint32_t& last_alert_ms,
                           v2v::AlertLevel& active_level) {
    const uint32_t now_ms = get_now_ms();
    uint32_t alert_count = prev_alert_count;
    v2v::AlertLevel latest_level = v2v::AlertLevel::None;

    if (xSemaphoreTake(g_engine_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        alert_count = g_ctx.alert_count;
        latest_level = g_ctx.last_alert_level;
        xSemaphoreGive(g_engine_mutex);
    }

    if (alert_count != prev_alert_count) {
        prev_alert_count = alert_count;
        last_alert_ms = now_ms;
        active_level = latest_level;
    } else if (active_level != v2v::AlertLevel::None &&
               static_cast<int32_t>(now_ms - last_alert_ms) >
                   static_cast<int32_t>(kAlertAutoClearMs)) {
        active_level = v2v::AlertLevel::None;
    }

    update_alert_pattern(active_level, now_ms);
}

void sensor_task(void* /*arg*/) {
    const auto uart_port = static_cast<uart_port_t>(CONFIG_V2V_GNSS_UART_NUM);
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(10); // 100 Hz

    int64_t prev_us = 0;
    bool has_prev = false;
    int64_t max_ekf_jitter_us = 0;
    uint32_t missed_ticks = 0U;
    uint32_t tick_count = 0U;

    for (;;) {
        const int64_t now_us = esp_timer_get_time();
        if (has_prev) {
            const int64_t dt_us = now_us - prev_us;
            const int64_t jitter_us = std::llabs(dt_us - 10000LL);
            if (jitter_us > max_ekf_jitter_us) {
                max_ekf_jitter_us = jitter_us;
            }
            if (dt_us > 15000LL) {
                ++missed_ticks;
            }
        }
        prev_us = now_us;
        has_prev = true;

        v2v::VectorSample sample{};
        v2v::VectorSample gnss_sample{};
        const bool ok_imu = g_ctx.imu_baro.sample_into(&sample);
        const bool ok_gnss = g_ctx.gnss.poll_uart(uart_port, &gnss_sample);

        if (ok_gnss) {
            sample.lat_e7 = gnss_sample.lat_e7;
            sample.lon_e7 = gnss_sample.lon_e7;
            sample.alt_cm = gnss_sample.alt_cm;
            sample.gnss_vx_cms = gnss_sample.gnss_vx_cms;
            sample.gnss_vy_cms = gnss_sample.gnss_vy_cms;
            sample.hdop_cm = gnss_sample.hdop_cm;
            sample.vdop_cm = gnss_sample.vdop_cm;
            sample.gnss_valid = gnss_sample.gnss_valid;
        }
        sample.timestamp_ms = ok_gnss && gnss_sample.timestamp_ms != 0U
                                  ? gnss_sample.timestamp_ms
                                  : get_now_ms();

        if (ok_imu || ok_gnss || sample.baro_valid) {
            if (xSemaphoreTake(g_engine_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                g_engine.step_sensors(sample);
                xSemaphoreGive(g_engine_mutex);
            }
        }

        ++tick_count;
        if (tick_count >= 500U) {
            const uint32_t drops = g_verify_drop_count.load(std::memory_order_relaxed);
            std::printf("STAT: ekf_max_jitter_us=%" PRId64 " ekf_missed=%" PRIu32
                        " verify_drops=%" PRIu32 "\n",
                        max_ekf_jitter_us, missed_ticks, drops);
            max_ekf_jitter_us = 0;
            missed_ticks = 0U;
            tick_count = 0U;
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

void radio_rx_task(void* /*arg*/) {
    uint8_t raw_buf[kV2vFrameLen]{};
    v2v::V2VPacket pkt{};

    for (;;) {
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (notified == 0U) {
            continue;
        }

        bool got_frame = false;
        if (xSemaphoreTake(g_radio_mutex, portMAX_DELAY) == pdTRUE) {
            uint16_t irq = 0;
            if (g_ctx.radio.handle_dio1_irq(&irq)) {
                if ((irq & kIrqTxDone) != 0U) {
                    g_tx_in_flight = false;
                }
                if ((irq & kIrqRxDone) != 0U) {
                    uint16_t len = 0;
                    if (g_ctx.radio.read_rx_frame(raw_buf, &len) && len == sizeof(pkt)) {
                        std::memcpy(&pkt, raw_buf, sizeof(pkt));
                        got_frame = true;
                    }
                }
                if ((irq & static_cast<uint16_t>(kIrqRxDone | kIrqTxDone | kIrqCrcErr)) != 0U) {
                    // SX1262 returns to Standby after TX/RX/CRC error; re-arm continuous RX.
                    (void)g_ctx.radio.start_rx();
                }
            }
            xSemaphoreGive(g_radio_mutex);
        }

        if (got_frame) {
            const uint32_t rx_ms = get_now_ms();
            v2v::RxHotpathCandidate cand{};
            if (xSemaphoreTake(g_engine_mutex, portMAX_DELAY) == pdTRUE) {
                cand = g_engine.evaluate_rx_hotpath(pkt, rx_ms);
                xSemaphoreGive(g_engine_mutex);
            }
            if (cand.needs_verify) {
                if (xQueueSend(g_verify_queue, &cand, 0) != pdTRUE) {
                    g_verify_drop_count.fetch_add(1U, std::memory_order_relaxed);
                }
            }
        }
    }
}

void crypto_verify_task(void* /*arg*/) {
    v2v::RxHotpathCandidate cand{};
    uint8_t pubkey_65[65]{};

    for (;;) {
        if (xQueueReceive(g_verify_queue, &cand, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        bool sig_ok = false;
        if (xSemaphoreTake(g_crypto_mutex, portMAX_DELAY) == pdTRUE) {
            if (g_ctx.crypto.backend() == CryptoBackend::MbedTls) {
                const bool found =
                    g_ctx.crypto.lookup_peer_pubkey(cand.pkt.pseudonym_id, pubkey_65);
                xSemaphoreGive(g_crypto_mutex);
                sig_ok = found &&
                         g_ctx.crypto.verify_packet_mbedtls_with_pubkey(&cand.pkt, pubkey_65);
            } else {
                sig_ok = g_ctx.crypto.verify_packet(&cand.pkt);
                xSemaphoreGive(g_crypto_mutex);
            }
        }

        v2v::RxAlertResult res{};
        if (xSemaphoreTake(g_engine_mutex, portMAX_DELAY) == pdTRUE) {
            res = g_engine.finalize_rx_verified(cand, sig_ok, get_now_ms());
            xSemaphoreGive(g_engine_mutex);
        }

        if (res.triggered && g_tx_task_handle != nullptr) {
            xTaskNotifyGive(g_tx_task_handle);
        }
    }
}

void tx_alert_task(void* /*arg*/) {
    uint32_t prev_alert_count = 0U;
    uint32_t last_alert_ms = 0U;
    v2v::AlertLevel active_level = v2v::AlertLevel::None;

    v2v::TxPreparedFrame tx_frame{};
    uint8_t priv_d[32]{};

    for (;;) {
        // Pre-TX alert refresh: immediate < 1 ms buzzer/LED actuation when woken by crypto_verify_task.
        refresh_alert_outputs(prev_alert_count, last_alert_ms, active_level);

        const uint32_t now_ms = get_now_ms();
        bool has_tx = false;
        if (xSemaphoreTake(g_engine_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            has_tx = g_engine.prepare_tx_frame(now_ms, &tx_frame);
            xSemaphoreGive(g_engine_mutex);
        }

        if (has_tx) {
            bool ready_to_tx = true;
            if (tx_frame.needs_sign) {
                ready_to_tx = false;
                if (xSemaphoreTake(g_crypto_mutex, portMAX_DELAY) == pdTRUE) {
                    if (g_ctx.crypto.backend() == CryptoBackend::MbedTls) {
                        const bool has_key = g_ctx.crypto.snapshot_local_privkey(priv_d);
                        xSemaphoreGive(g_crypto_mutex);
                        ready_to_tx =
                            has_key &&
                            g_ctx.crypto.sign_packet_mbedtls_with_privkey(
                                tx_frame.pkt.pseudonym_id, priv_d, &tx_frame.pkt);
                    } else {
                        ready_to_tx =
                            g_ctx.crypto.sign_packet(tx_frame.pkt.pseudonym_id, &tx_frame.pkt);
                        xSemaphoreGive(g_crypto_mutex);
                    }
                }
            }

            if (ready_to_tx) {
                bool tx_ok = false;
                for (uint8_t attempt = 0; attempt < 3U; ++attempt) {
                    if (xSemaphoreTake(g_radio_mutex, portMAX_DELAY) == pdTRUE) {
                        if (g_tx_in_flight &&
                            static_cast<uint32_t>(get_now_ms() - g_tx_start_ms) >
                                kTxInFlightTimeoutMs) {
                            g_tx_in_flight = false;
                            (void)g_ctx.radio.start_rx();
                        }
                        if (!g_tx_in_flight &&
                            g_ctx.radio.is_channel_clear(
                                static_cast<int16_t>(CONFIG_V2V_LBT_CCA_THRESH_DBM))) {
                            tx_ok = g_ctx.radio.transmit_frame(
                                reinterpret_cast<const uint8_t*>(&tx_frame.pkt),
                                sizeof(tx_frame.pkt),
                                tx_frame.tx_power_dbm);
                            if (tx_ok) {
                                g_tx_in_flight = true;
                                g_tx_start_ms = get_now_ms();
                            }
                        }
                        xSemaphoreGive(g_radio_mutex);
                    }

                    if (tx_ok) {
                        break;
                    }
                    if (attempt + 1U < 3U) {
                        const uint32_t backoff_ms =
                            1U + ((esp_random() ^ static_cast<uint32_t>(CONFIG_V2V_NODE_ID)) % 4U);
                        vTaskDelay(std::max<TickType_t>(1, pdMS_TO_TICKS(backoff_ms)));
                    }
                }

                if (tx_ok && xSemaphoreTake(g_engine_mutex, portMAX_DELAY) == pdTRUE) {
                    g_engine.commit_tx_sent(get_now_ms(), tx_frame.is_relay);
                    xSemaphoreGive(g_engine_mutex);
                }
            }

            // Post-TX alert refresh: actuate any alert verified during signing/LBT immediately.
            refresh_alert_outputs(prev_alert_count, last_alert_ms, active_level);
        }

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}

bool init_alert_and_radio_gpio() {
    gpio_config_t out_cfg{};
    out_cfg.pin_bit_mask = (1ULL << CONFIG_V2V_BUZZER_GPIO) |
                           (1ULL << CONFIG_V2V_LED_GPIO) |
                           (1ULL << CONFIG_V2V_SX1262_RESET_GPIO);
    out_cfg.mode = GPIO_MODE_OUTPUT;
    out_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    out_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&out_cfg) != ESP_OK) {
        return false;
    }
    set_alert_outputs(0);
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_V2V_SX1262_RESET_GPIO), 1);

    gpio_config_t busy_cfg{};
    busy_cfg.pin_bit_mask = (1ULL << CONFIG_V2V_SX1262_BUSY_GPIO);
    busy_cfg.mode = GPIO_MODE_INPUT;
    busy_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    busy_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    busy_cfg.intr_type = GPIO_INTR_DISABLE;
    if (gpio_config(&busy_cfg) != ESP_OK) {
        return false;
    }

    gpio_config_t dio1_cfg{};
    dio1_cfg.pin_bit_mask = (1ULL << CONFIG_V2V_SX1262_DIO1_GPIO);
    dio1_cfg.mode = GPIO_MODE_INPUT;
    dio1_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    dio1_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
    dio1_cfg.intr_type = GPIO_INTR_POSEDGE;
    return gpio_config(&dio1_cfg) == ESP_OK;
}

void reset_sx1262() {
    const auto rst = static_cast<gpio_num_t>(CONFIG_V2V_SX1262_RESET_GPIO);
    const auto busy = static_cast<gpio_num_t>(CONFIG_V2V_SX1262_BUSY_GPIO);
    gpio_set_level(rst, 0);
    vTaskDelay(pdMS_TO_TICKS(2));
    gpio_set_level(rst, 1);
    for (int i = 0; i < 50; ++i) {
        if (gpio_get_level(busy) == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

bool init_spi_radio(spi_device_handle_t* out_spi) {
    spi_bus_config_t bus_cfg{};
    bus_cfg.mosi_io_num = CONFIG_V2V_SX1262_MOSI_GPIO;
    bus_cfg.miso_io_num = CONFIG_V2V_SX1262_MISO_GPIO;
    bus_cfg.sclk_io_num = CONFIG_V2V_SX1262_SCK_GPIO;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 256;
    if (spi_bus_initialize(SPI2_HOST, &bus_cfg, SPI_DMA_CH_AUTO) != ESP_OK) {
        return false;
    }

    spi_device_interface_config_t dev_cfg{};
    dev_cfg.clock_speed_hz = 8 * 1000 * 1000;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = CONFIG_V2V_SX1262_CS_GPIO;
    dev_cfg.queue_size = 4;
    return spi_bus_add_device(SPI2_HOST, &dev_cfg, out_spi) == ESP_OK;
}

bool init_i2c_devices(i2c_master_dev_handle_t* out_imu,
                      i2c_master_dev_handle_t* out_baro,
                      i2c_master_dev_handle_t* out_atecc) {
    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.i2c_port = static_cast<i2c_port_num_t>(CONFIG_V2V_I2C_PORT);
    bus_cfg.scl_io_num = static_cast<gpio_num_t>(CONFIG_V2V_I2C_SCL_GPIO);
    bus_cfg.sda_io_num = static_cast<gpio_num_t>(CONFIG_V2V_I2C_SDA_GPIO);
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = 1;

    i2c_master_bus_handle_t bus = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        return false;
    }

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.scl_speed_hz = static_cast<uint32_t>(CONFIG_V2V_I2C_FREQ_HZ);

    dev_cfg.device_address = static_cast<uint16_t>(CONFIG_V2V_IMU_I2C_ADDR);
    if (i2c_master_bus_add_device(bus, &dev_cfg, out_imu) != ESP_OK) {
        return false;
    }

    dev_cfg.device_address = static_cast<uint16_t>(CONFIG_V2V_BARO_I2C_ADDR);
    if (i2c_master_bus_add_device(bus, &dev_cfg, out_baro) != ESP_OK) {
        return false;
    }

    dev_cfg.device_address = static_cast<uint16_t>(CONFIG_V2V_ATECC_I2C_ADDR);
    return i2c_master_bus_add_device(bus, &dev_cfg, out_atecc) == ESP_OK;
}

bool init_gnss_uart() {
    const auto port = static_cast<uart_port_t>(CONFIG_V2V_GNSS_UART_NUM);
    uart_config_t cfg{};
    cfg.baud_rate = CONFIG_V2V_GNSS_BAUD_RATE;
    cfg.data_bits = UART_DATA_8_BITS;
    cfg.parity = UART_PARITY_DISABLE;
    cfg.stop_bits = UART_STOP_BITS_1;
    cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    cfg.source_clk = UART_SCLK_DEFAULT;

    if (uart_driver_install(port, 1024, 0, 0, nullptr, 0) != ESP_OK) {
        return false;
    }
    if (uart_param_config(port, &cfg) != ESP_OK) {
        return false;
    }
    return uart_set_pin(port,
                        CONFIG_V2V_GNSS_TX_GPIO,
                        CONFIG_V2V_GNSS_RX_GPIO,
                        UART_PIN_NO_CHANGE,
                        UART_PIN_NO_CHANGE) == ESP_OK;
}

} // namespace

void run_runtime_tasks() {
    std::printf("=== V2V ESP32-S3 Runtime Mode Start (node=0x%08" PRIX32 ") ===\n",
                static_cast<uint32_t>(CONFIG_V2V_NODE_ID));

    g_engine_mutex = xSemaphoreCreateMutexStatic(&g_engine_mutex_buf);
    g_radio_mutex = xSemaphoreCreateMutexStatic(&g_radio_mutex_buf);
    g_crypto_mutex = xSemaphoreCreateMutexStatic(&g_crypto_mutex_buf);
    g_verify_queue = xQueueCreateStatic(kVerifyQueueDepth,
                                        sizeof(v2v::RxHotpathCandidate),
                                        g_verify_queue_storage,
                                        &g_verify_queue_buf);
    if (!g_engine_mutex || !g_radio_mutex || !g_crypto_mutex || !g_verify_queue) {
        std::printf("ERR: failed to create static sync primitives\n");
        return;
    }

    g_tx_in_flight = false;
    g_tx_start_ms = 0U;
    g_verify_drop_count.store(0U, std::memory_order_relaxed);
    g_rx_task_handle = nullptr;
    g_tx_task_handle = nullptr;

    if (!init_alert_and_radio_gpio()) {
        std::printf("ERR: GPIO init failed\n");
        return;
    }

    spi_device_handle_t spi = nullptr;
    if (!init_spi_radio(&spi)) {
        std::printf("ERR: SPI2 init failed\n");
        return;
    }

    i2c_master_dev_handle_t imu_dev = nullptr;
    i2c_master_dev_handle_t baro_dev = nullptr;
    i2c_master_dev_handle_t atecc_dev = nullptr;
    if (!init_i2c_devices(&imu_dev, &baro_dev, &atecc_dev)) {
        std::printf("ERR: I2C0 init failed\n");
        return;
    }

    if (!init_gnss_uart()) {
        std::printf("ERR: UART GNSS init failed\n");
        return;
    }

    g_ctx.gnss.reset();
    (void)g_ctx.imu_baro.init(imu_dev, baro_dev);
    if (!g_ctx.crypto.init(CryptoBackend::Atecc608c, atecc_dev)) {
        (void)g_ctx.crypto.init(CryptoBackend::MbedTls);
    }
    (void)g_ctx.crypto.generate_ephemeral_keypair(static_cast<uint32_t>(CONFIG_V2V_NODE_ID));

    reset_sx1262();
    (void)g_ctx.radio.init(spi, kDefaultFreqHz,
                           static_cast<uint32_t>(CONFIG_V2V_SX1262_BITRATE_BPS));

    esp32_hal_bind(&g_ctx, &g_ops);
    v2v::V2VConfig cfg{};
#ifdef CONFIG_V2V_DRONE_3D_MODE
    cfg.drone_3d_mode = 1;
    cfg.a_max_mps2 = 25.0f;
#endif
#ifdef CONFIG_V2V_ENABLE_TTL_RELAY
    cfg.enable_ttl_relay = 1;
#endif
    g_engine.init(static_cast<uint32_t>(CONFIG_V2V_NODE_ID), cfg, g_ops);

    // Create consumer, TX, and RX tasks BEFORE enabling DIO1 ISR and continuous RX.
    g_tx_task_handle = xTaskCreateStaticPinnedToCore(
        &tx_alert_task, "v2v_tx_alert", kTxAlertStackBytes, nullptr, 4,
        g_tx_stack, &g_tx_tcb, 0);

    (void)xTaskCreateStaticPinnedToCore(
        &crypto_verify_task, "v2v_crypto", kCryptoVerifyStackBytes, nullptr, 5,
        g_crypto_stack, &g_crypto_tcb, 1);

    g_rx_task_handle = xTaskCreateStaticPinnedToCore(
        &radio_rx_task, "v2v_rx", kRadioRxStackBytes, nullptr, 7,
        g_rx_stack, &g_rx_tcb, 1);

    const esp_err_t isr_svc = gpio_install_isr_service(0);
    if (isr_svc == ESP_OK || isr_svc == ESP_ERR_INVALID_STATE) {
        (void)gpio_isr_handler_add(static_cast<gpio_num_t>(CONFIG_V2V_SX1262_DIO1_GPIO),
                                   &dio1_isr_handler, nullptr);
    }

    if (xSemaphoreTake(g_radio_mutex, portMAX_DELAY) == pdTRUE) {
        (void)g_ctx.radio.start_rx();
        xSemaphoreGive(g_radio_mutex);
    }

    // Start sensor_task last so EKF begins populating host state after radio/tasks are live.
    (void)xTaskCreateStaticPinnedToCore(
        &sensor_task, "v2v_sensor", kSensorStackBytes, nullptr, 5,
        g_sensor_stack, &g_sensor_tcb, 0);

    std::printf("INFO: V2V runtime tasks started (sensor@Core0, tx_alert@Core0, rx@Core1, "
                "crypto@Core1, bitrate=%d bps, cca=%d dBm)\n",
                CONFIG_V2V_SX1262_BITRATE_BPS, CONFIG_V2V_LBT_CCA_THRESH_DBM);
}

} // namespace v2v_esp32
