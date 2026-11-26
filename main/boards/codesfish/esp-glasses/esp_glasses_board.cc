#include "wifi_board.h"
#include "codecs/no_audio_codec.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "sleep_timer.h"
#include "power_manager.h"
#include "mcp_server.h"

#include <esp_log.h>
#include "i2c_device.h"
#include <driver/i2c_master.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/sdmmc_host.h>
#include <driver/sdmmc_types.h>
#include <esp_vfs_fat.h>
#include <sdmmc_cmd.h>
#include <wifi_manager.h>
#include <esp_timer.h>
#include "esp_video.h"
#include "jpg/image_to_jpeg.h"

#include <sys/stat.h>
#include <ctime>
#include <cmath>
#include <thread>
#include <atomic>
#include <string>

#include "led/led.h"

#define TAG "esp_glasses_board"

#ifndef AUDIO_SPKR_EN_ACTIVE_LOW
#define AUDIO_SPKR_EN_ACTIVE_LOW 0
#endif
#define SPKR_EN_LEVEL_ON  (AUDIO_SPKR_EN_ACTIVE_LOW ? 0 : 1)
#define SPKR_EN_LEVEL_OFF (AUDIO_SPKR_EN_ACTIVE_LOW ? 1 : 0)

// ZTS6872SE 是 PDM 数字麦克风。本板 PDM CLK 与扬声器 BCLK 共用 GPIO3：
// - 扬声器使用 I2S1 标准主模式，且通道常开，持续提供 1.536 MHz BCLK（24 kHz × 64）；
// - 麦克风使用 I2S0 PDM 从模式，由外部 BCLK 驱动，硬件 PDM2PCM 直接输出 24 kHz PCM。
// 输入 24 kHz 会由 AudioService 自动重采样到 16 kHz。
class EspGlassesAudioCodec : public AudioCodec {
public:
    EspGlassesAudioCodec(int input_sample_rate, int output_sample_rate,
                         gpio_num_t spk_bclk, gpio_num_t spk_ws, gpio_num_t spk_dout,
                         gpio_num_t mic_clk, gpio_num_t mic_din,
                         gpio_num_t pa_enable_gpio)
        : pa_enable_gpio_(pa_enable_gpio) {
        input_sample_rate_ = input_sample_rate;
        output_sample_rate_ = output_sample_rate;
        duplex_ = false;
        input_channels_ = 1;
        input_reference_ = false;

        if (pa_enable_gpio_ != GPIO_NUM_NC) {
            gpio_config_t io_conf = {
                .pin_bit_mask = (1ULL << pa_enable_gpio_),
                .mode = GPIO_MODE_OUTPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_DISABLE,
            };
            ESP_ERROR_CHECK(gpio_config(&io_conf));
            gpio_set_level(pa_enable_gpio_, SPKR_EN_LEVEL_OFF);
        }

        // ---- 扬声器：I2S1 STD 主模式，单声道数据复制到左右 slot ----
        i2s_chan_config_t tx_chan_cfg = {
            .id = XIAOZHI_I2S_PORT(1),
            .role = I2S_ROLE_MASTER,
            .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
            .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
            .auto_clear_after_cb = true,
            .auto_clear_before_cb = false,
            .intr_priority = 0,
        };
        ESP_ERROR_CHECK(i2s_new_channel(&tx_chan_cfg, &tx_handle_, nullptr));

        i2s_std_config_t tx_std_cfg = {
            .clk_cfg = {
                .sample_rate_hz = (uint32_t)output_sample_rate_,
                .clk_src = I2S_CLK_SRC_DEFAULT,
                .mclk_multiple = I2S_MCLK_MULTIPLE_256,
#ifdef I2S_HW_VERSION_2
                .ext_clk_freq_hz = 0,
#endif
            },
            .slot_cfg = {
                .data_bit_width = I2S_DATA_BIT_WIDTH_32BIT,
                .slot_bit_width = I2S_SLOT_BIT_WIDTH_AUTO,
                .slot_mode = I2S_SLOT_MODE_MONO,
                .slot_mask = I2S_STD_SLOT_BOTH,
                .ws_width = I2S_DATA_BIT_WIDTH_32BIT,
                .ws_pol = false,
                .bit_shift = true,
#ifdef I2S_HW_VERSION_2
                .left_align = true,
                .big_endian = false,
                .bit_order_lsb = false,
#endif
            },
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = spk_bclk,
                .ws = spk_ws,
                .dout = spk_dout,
                .din = I2S_GPIO_UNUSED,
                .invert_flags = {
                    .mclk_inv = false,
                    .bclk_inv = false,
                    .ws_inv = false,
                },
            },
        };
        ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle_, &tx_std_cfg));

        // ---- 麦克风：I2S0 PDM 从模式，CLK 由扬声器 BCLK 提供 ----
        i2s_chan_config_t rx_chan_cfg = {
            .id = XIAOZHI_I2S_PORT(0),
            .role = I2S_ROLE_SLAVE,
            .dma_desc_num = AUDIO_CODEC_DMA_DESC_NUM,
            .dma_frame_num = AUDIO_CODEC_DMA_FRAME_NUM,
            .auto_clear_after_cb = true,
            .auto_clear_before_cb = false,
            .intr_priority = 0,
        };
        ESP_ERROR_CHECK(i2s_new_channel(&rx_chan_cfg, nullptr, &rx_handle_));

        i2s_pdm_rx_config_t pdm_rx_cfg = {
            .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG((uint32_t)input_sample_rate_),
            // S3 支持硬件 PDM2PCM，直接按 16 bit PCM 读取
            .slot_cfg = I2S_PDM_RX_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {
                .clk = mic_clk,
                .din = mic_din,
                .invert_flags = {
                    .clk_inv = false,
                },
            },
        };
        ESP_ERROR_CHECK(i2s_channel_init_pdm_rx_mode(rx_handle_, &pdm_rx_cfg));

        ESP_LOGI(TAG, "Audio codec(PDM slave): in=%d out=%d", input_sample_rate_, output_sample_rate_);
        ESP_LOGI(TAG, "  SPK: BCLK=%d LRCLK=%d DOUT=%d (slot=BOTH)", spk_bclk, spk_ws, spk_dout);
        ESP_LOGI(TAG, "  MIC: PDM CLK=%d DIN=%d", mic_clk, mic_din);
    }

    ~EspGlassesAudioCodec() override {
        if (rx_handle_ != nullptr) {
            i2s_channel_disable(rx_handle_);
            i2s_del_channel(rx_handle_);
        }
        if (tx_handle_ != nullptr) {
            i2s_channel_disable(tx_handle_);
            i2s_del_channel(tx_handle_);
        }
    }

    void Start() override {
        AudioCodec::Start();
        if (!channels_enabled_) {
            // TX 常开：既输出音频，也为 PDM 麦克风提供 BCLK
            ESP_ERROR_CHECK(i2s_channel_enable(tx_handle_));
            ESP_ERROR_CHECK(i2s_channel_enable(rx_handle_));
            channels_enabled_ = true;
        }
    }

    void EnableOutput(bool enable) override {
        AudioCodec::EnableOutput(enable);
        if (pa_enable_gpio_ != GPIO_NUM_NC) {
            gpio_set_level(pa_enable_gpio_, enable ? SPKR_EN_LEVEL_ON : SPKR_EN_LEVEL_OFF);
            ESP_LOGI(TAG, "PA enable: %s", enable ? "ON" : "OFF");
        }
    }

protected:
    int Read(int16_t* dest, int samples) override {
        size_t bytes_read = 0;
        if (i2s_channel_read(rx_handle_, dest, samples * sizeof(int16_t), &bytes_read, pdMS_TO_TICKS(200)) != ESP_OK) {
            return 0;
        }

        int read_samples = bytes_read / sizeof(int16_t);
        if (input_gain_ > 0.0f) {
            for (int i = 0; i < read_samples; i++) {
                int32_t amplified = static_cast<int32_t>(dest[i] * input_gain_);
                dest[i] = (amplified > INT16_MAX) ? INT16_MAX : (amplified < -INT16_MAX) ? -INT16_MAX : (int16_t)amplified;
            }
        }
        if (debug_log_count_++ % 100 == 0) {
            int32_t max_abs = 0;
            for (int i = 0; i < read_samples; i++) {
                int32_t v = dest[i] < 0 ? -dest[i] : dest[i];
                if (v > max_abs) max_abs = v;
            }
            ESP_LOGI(TAG, "PDM read %d samples: max_abs=%ld", read_samples, (long)max_abs);
        }
        return read_samples;
    }

    int Write(const int16_t* data, int samples) override {
        if (write_buffer_.size() < static_cast<size_t>(samples)) {
            write_buffer_.resize(samples);
        }

        // 与 NoAudioCodec 一致的音量曲线：0-100 → 0-65536
        int32_t volume_factor = pow(double(output_volume_) / 100.0, 2) * 65536;
        for (int i = 0; i < samples; i++) {
            int64_t temp = int64_t(data[i]) * volume_factor;
            if (temp > INT32_MAX) {
                write_buffer_[i] = INT32_MAX;
            } else if (temp < INT32_MIN) {
                write_buffer_[i] = INT32_MIN;
            } else {
                write_buffer_[i] = static_cast<int32_t>(temp);
            }
        }

        size_t bytes_written = 0;
        if (i2s_channel_write(tx_handle_, write_buffer_.data(), samples * sizeof(int32_t), &bytes_written, portMAX_DELAY) != ESP_OK) {
            return 0;
        }
        return bytes_written / sizeof(int32_t);
    }

private:
    gpio_num_t pa_enable_gpio_;
    std::vector<int32_t> write_buffer_;
    bool channels_enabled_ = false;
    int debug_log_count_ = 0;
};

#define LED_STANDBY_BRIGHTNESS  8
#define LED_RECORDING_BRIGHTNESS 128
#define LED_PHOTO_BRIGHTNESS    255

#define SDCARD_MOUNT_POINT      "/sdcard"
#define PHOTO_DIR               SDCARD_MOUNT_POINT "/photos"
#define VIDEO_DIR               SDCARD_MOUNT_POINT "/videos"

class EspEyeLed : public Led {
public:
    EspEyeLed(gpio_num_t gpio) : gpio_(gpio) {
        ledc_timer_config_t ledc_timer = {
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .duty_resolution = LEDC_TIMER_8_BIT,
            .timer_num = LEDC_TIMER_0,
            .freq_hz = 1000,
            .clk_cfg = LEDC_AUTO_CLK,
            .deconfigure = false
        };
        ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

        ledc_channel_config_t ledc_channel = {
            .gpio_num = gpio,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = LEDC_CHANNEL_0,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
            .flags = {
                .output_invert = 0
            }
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));

        esp_timer_create_args_t timer_args = {
            .callback = [](void* arg) {
                auto self = static_cast<EspEyeLed*>(arg);
                self->OnBlinkTimer();
            },
            .arg = this,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "led_blink_timer",
            .skip_unhandled_events = false,
        };
        ESP_ERROR_CHECK(esp_timer_create(&timer_args, &blink_timer_));
    }

    ~EspEyeLed() {
        esp_timer_stop(blink_timer_);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

    void TurnOn(uint8_t brightness) {
        esp_timer_stop(blink_timer_);
        blink_active_ = false;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, brightness);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

    void TurnOff() {
        esp_timer_stop(blink_timer_);
        blink_active_ = false;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

    void StartBlink(uint8_t brightness, int interval_ms) {
        esp_timer_stop(blink_timer_);
        blink_brightness_ = brightness;
        blink_interval_ms_ = interval_ms;
        blink_active_ = true;
        blink_on_ = true;
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, brightness);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
        esp_timer_start_periodic(blink_timer_, interval_ms * 1000);
    }

    void OnStateChanged() {
        if (camera_enabled_) {
            StartBlink(LED_RECORDING_BRIGHTNESS, 500);
        } else {
            TurnOn(LED_STANDBY_BRIGHTNESS);
        }
    }

    void SetCameraEnabled(bool enabled) {
        camera_enabled_ = enabled;
        OnStateChanged();
    }

private:
    gpio_num_t gpio_;
    esp_timer_handle_t blink_timer_ = nullptr;
    uint8_t blink_brightness_ = 0;
    int blink_interval_ms_ = 0;
    bool blink_active_ = false;
    bool blink_on_ = true;
    bool camera_enabled_ = false;

    void OnBlinkTimer() {
        blink_on_ = !blink_on_;
        if (blink_on_) {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, blink_brightness_);
        } else {
            ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        }
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
};

class CustomBoard : public WifiBoard {
private:
    Button boot_button_;
    Button power_button_;
    i2c_master_bus_handle_t i2c_bus_;
    EspVideo* camera_ = nullptr;
    EspEyeLed* esp_eye_led_ = nullptr;
    bool camera_enabled_ = false;
    bool sdcard_mounted_ = false;
    bool video_recording_ = false;
    std::thread video_thread_;
    std::atomic<bool> video_stop_flag_{false};
    sdmmc_card_t* sdcard_ = nullptr;

    void InitializeSdCard() {
        gpio_config_t io_conf = {
            .pin_bit_mask = (1ULL << TF_CARD_PIN_EN),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&io_conf);
        gpio_set_level(TF_CARD_PIN_EN, 1);
    }

    bool MountSdCard() {
        if (sdcard_mounted_) return true;

        gpio_set_level(TF_CARD_PIN_EN, 0);
        vTaskDelay(pdMS_TO_TICKS(500));

        sdmmc_host_t host = SDMMC_HOST_DEFAULT();
        host.flags = SDMMC_HOST_FLAG_1BIT | SDMMC_HOST_FLAG_DEINIT_ARG;
        host.max_freq_khz = SDMMC_FREQ_PROBING;

        sdmmc_slot_config_t slot_config = {};
        slot_config.clk = TF_CARD_PIN_CLK;
        slot_config.cmd = TF_CARD_PIN_CMD;
        slot_config.d0 = TF_CARD_PIN_DTA0;
        slot_config.d1 = GPIO_NUM_NC;
        slot_config.d2 = GPIO_NUM_NC;
        slot_config.d3 = GPIO_NUM_NC;
        slot_config.d4 = GPIO_NUM_NC;
        slot_config.d5 = GPIO_NUM_NC;
        slot_config.d6 = GPIO_NUM_NC;
        slot_config.d7 = GPIO_NUM_NC;
        slot_config.cd = SDMMC_SLOT_NO_CD;
        slot_config.wp = SDMMC_SLOT_NO_WP;
        slot_config.width = 1;
        slot_config.flags = SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

        esp_vfs_fat_sdmmc_mount_config_t mount_config = {
            .format_if_mount_failed = false,
            .max_files = 5,
            .allocation_unit_size = 16 * 1024,
            .disk_status_check_enable = true,
        };

        esp_err_t ret = esp_vfs_fat_sdmmc_mount(SDCARD_MOUNT_POINT, &host, &slot_config, &mount_config, &sdcard_);
        if (ret == ESP_OK) {
            sdmmc_card_print_info(stdout, sdcard_);
            ESP_LOGI(TAG, "SD card mounted at %s", SDCARD_MOUNT_POINT);
            sdcard_mounted_ = true;
            mkdir(PHOTO_DIR, 0755);
            mkdir(VIDEO_DIR, 0755);
            return true;
        } else {
            ESP_LOGW(TAG, "Failed to mount SD card: %s", esp_err_to_name(ret));
            gpio_set_level(TF_CARD_PIN_EN, 1);
            return false;
        }
    }

    void UnmountSdCard() {
        if (!sdcard_mounted_) return;

        esp_vfs_fat_sdcard_unmount(SDCARD_MOUNT_POINT, sdcard_);
        sdcard_ = nullptr;
        sdcard_mounted_ = false;
        gpio_set_level(TF_CARD_PIN_EN, 1);
        ESP_LOGI(TAG, "SD card unmounted");
    }

    void InitializeI2c() {
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = (i2c_port_t)0,
            .sda_io_num = I2C_SDA_IO,
            .scl_io_num = I2C_SCL_IO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
    }

    void InitializeButtons() {
        boot_button_.OnClick([this]() {
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting && !WifiManager::GetInstance().IsConnected()) {
                ResetWifiConfiguration();
            }
            app.ToggleChatState();
        });

        power_button_.OnClick([this]() {
            ToggleCamera();
        });
    }

    EspVideo* CreateCamera() {
        static esp_cam_ctlr_dvp_pin_config_t dvp_pin_config = {
            .data_width = CAM_CTLR_DATA_WIDTH_8,
            .data_io = {
                [0] = CAMERA_PIN_D2,
                [1] = CAMERA_PIN_D3,
                [2] = CAMERA_PIN_D4,
                [3] = CAMERA_PIN_D5,
                [4] = CAMERA_PIN_D6,
                [5] = CAMERA_PIN_D7,
                [6] = CAMERA_PIN_D8,
                [7] = CAMERA_PIN_D9,
            },
            .vsync_io = CAMERA_PIN_VSYNC,
            .de_io = CAMERA_PIN_HREF,
            .pclk_io = CAMERA_PIN_PCLK,
            .xclk_io = CAMERA_PIN_XCLK,
        };

        // SCCB 复用板级 I2C 总线（与 CW2015 等共用 GPIO11/17）
        esp_video_init_sccb_config_t sccb_config = {
            .init_sccb = false,
            .i2c_handle = i2c_bus_,
            .freq = 100000,
        };

        esp_video_init_dvp_config_t dvp_config = {
            .sccb_config = sccb_config,
            .reset_pin = CAMERA_PIN_RESET,
            .pwdn_pin = CAMERA_PIN_PWDN,
            .dvp_pin = dvp_pin_config,
            .xclk_freq = XCLK_FREQ_HZ,
        };

        esp_video_init_config_t video_config = {
            .dvp = &dvp_config,
        };

        return new EspVideo(video_config);
    }

    void PowerOnCamera() {
        if (CAMERA_PIN_PWDN != GPIO_NUM_NC) {
            gpio_set_level(CAMERA_PIN_PWDN, 0);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (CAMERA_PIN_RESET != GPIO_NUM_NC) {
            gpio_set_level(CAMERA_PIN_RESET, 0);
            vTaskDelay(pdMS_TO_TICKS(10));
            gpio_set_level(CAMERA_PIN_RESET, 1);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    void PowerOffCamera() {
        if (CAMERA_PIN_PWDN != GPIO_NUM_NC) {
            gpio_set_level(CAMERA_PIN_PWDN, 1);
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    // 临时诊断：确认摄像头 SCCB 总线与 GC2145 是否能正常应答
    void DiagnoseCameraI2c() {
        ESP_LOGW(TAG, "Camera I2C diag: SDA=%d SCL=%d, XCLK=%d", I2C_SDA_IO, I2C_SCL_IO, CAMERA_PIN_XCLK);

        // 先判断 GPIO42 到底是 XCLK 还是摄像头电源使能：
        // 若常高/常低时 0x3C 仍有应答，说明它是电源控制脚而不是时钟脚
        bool xclk_on = false;
        if (CAMERA_PIN_XCLK != GPIO_NUM_NC) {
            ledc_timer_config_t dc_timer = {
                .speed_mode = LEDC_LOW_SPEED_MODE,
                .duty_resolution = LEDC_TIMER_10_BIT,
                .timer_num = LEDC_TIMER_2,
                .freq_hz = 1000,
                .clk_cfg = LEDC_AUTO_CLK,
            };
            ledc_channel_config_t dc_channel = {
                .gpio_num = CAMERA_PIN_XCLK,
                .speed_mode = LEDC_LOW_SPEED_MODE,
                .channel = LEDC_CHANNEL_2,
                .intr_type = LEDC_INTR_DISABLE,
                .timer_sel = LEDC_TIMER_2,
                .duty = 1023,
                .hpoint = 0,
            };
            if (ledc_timer_config(&dc_timer) == ESP_OK && ledc_channel_config(&dc_channel) == ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(200));
                int found = 0;
                for (uint8_t addr = 0x08; addr < 0x78; addr++) {
                    if (i2c_master_probe(i2c_bus_, addr, 50) == ESP_OK) {
                        ESP_LOGW(TAG, "  [DC-HIGH] I2C device at 0x%02X", addr);
                        found++;
                    }
                }
                ESP_LOGW(TAG, "  [DC-HIGH] total %d device(s)", found);

                i2c_device_config_t cam_cfg = {
                    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                    .device_address = 0x3C,
                    .scl_speed_hz = 100000,
                };
                i2c_master_dev_handle_t cam_dev = nullptr;
                if (i2c_master_bus_add_device(i2c_bus_, &cam_cfg, &cam_dev) == ESP_OK) {
                    uint8_t reg = 0xF0, val = 0;
                    esp_err_t ret = i2c_master_transmit_receive(cam_dev, &reg, 1, &val, 1, 100);
                    ESP_LOGW(TAG, "  [DC-HIGH] GC2145 0xF0: ret=%s val=0x%02X",
                             esp_err_to_name(ret), val);
                    i2c_master_bus_rm_device(cam_dev);
                }

                ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, 0);
                ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2);
                vTaskDelay(pdMS_TO_TICKS(100));
                found = 0;
                for (uint8_t addr = 0x08; addr < 0x78; addr++) {
                    if (i2c_master_probe(i2c_bus_, addr, 50) == ESP_OK) {
                        ESP_LOGW(TAG, "  [DC-LOW] I2C device at 0x%02X", addr);
                        found++;
                    }
                }
                ESP_LOGW(TAG, "  [DC-LOW] total %d device(s)", found);

                // 切换到 24MHz 方波作为 XCLK（GC2145 模组标称 24MHz）
                // 必须用 APB 80MHz 时钟：XTAL 40MHz 下 24MHz 的分频系数 < 1，无法实现
                ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, 0);
                ledc_timer_config_t timer_cfg = {
                    .speed_mode = LEDC_LOW_SPEED_MODE,
                    .duty_resolution = LEDC_TIMER_1_BIT,
                    .timer_num = LEDC_TIMER_2,
                    .freq_hz = 24000000,
                    .clk_cfg = LEDC_USE_APB_CLK,
                };
                ledc_channel_config_t channel_cfg = {
                    .gpio_num = CAMERA_PIN_XCLK,
                    .speed_mode = LEDC_LOW_SPEED_MODE,
                    .channel = LEDC_CHANNEL_2,
                    .intr_type = LEDC_INTR_DISABLE,
                    .timer_sel = LEDC_TIMER_2,
                    .duty = 1,
                    .hpoint = 0,
                };
                xclk_on = ledc_timer_config(&timer_cfg) == ESP_OK &&
                          ledc_channel_config(&channel_cfg) == ESP_OK;
                if (xclk_on) {
                    vTaskDelay(pdMS_TO_TICKS(50));
                    ESP_LOGW(TAG, "  XCLK = 24MHz (APB clock)");
                } else {
                    ESP_LOGE(TAG, "  failed to start XCLK");
                }
            } else {
                ESP_LOGE(TAG, "  failed to drive GPIO42");
            }
        }

        ESP_LOGW(TAG, "  idle levels: SDA=%d SCL=%d",
                 gpio_get_level(I2C_SDA_IO), gpio_get_level(I2C_SCL_IO));

        int found = 0;
        for (uint8_t addr = 0x08; addr < 0x78; addr++) {
            if (i2c_master_probe(i2c_bus_, addr, 50) == ESP_OK) {
                ESP_LOGW(TAG, "  I2C device at 0x%02X", addr);
                found++;
            }
        }
        ESP_LOGW(TAG, "  total %d device(s)", found);

        // 用不同速率读寄存器：如果低速能读对，说明总线上升沿太慢（上拉太弱）
        auto read_reg = [&](uint8_t addr, uint8_t reg, uint32_t hz, const char* name) {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = addr,
                .scl_speed_hz = hz,
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) != ESP_OK) {
                ESP_LOGE(TAG, "  %s @%lukHz: add device failed", name, (unsigned long)(hz / 1000));
                return;
            }
            uint8_t val = 0;
            esp_err_t ret = i2c_master_transmit_receive(dev, &reg, 1, &val, 1, 100);
            ESP_LOGW(TAG, "  %s reg 0x%02X @%lukHz: ret=%s val=0x%02X",
                     name, reg, (unsigned long)(hz / 1000), esp_err_to_name(ret), val);
            i2c_master_bus_rm_device(dev);
        };

        for (uint32_t hz : {100000u, 10000u, 1000u}) {
            read_reg(0x62, 0x00, hz, "CW2015");
        }
        for (uint32_t hz : {100000u, 10000u, 1000u}) {
            read_reg(0x3C, 0xF0, hz, "GC2145");
        }

        // 打印连续寄存器，确认是“全部为 0”还是只有个别寄存器为 0
        auto dump_regs = [&](uint8_t addr, uint8_t start, int count, const char* name) {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = addr,
                .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) != ESP_OK) {
                return;
            }
            std::string line;
            char item[8];
            for (int i = 0; i < count; i++) {
                uint8_t reg = start + i;
                uint8_t val = 0;
                esp_err_t ret = i2c_master_transmit_receive(dev, &reg, 1, &val, 1, 100);
                snprintf(item, sizeof(item), " %02X", ret == ESP_OK ? val : 0xEE);
                line += item;
            }
            ESP_LOGW(TAG, "  %s[0x%02X..]:%s", name, start, line.c_str());
            i2c_master_bus_rm_device(dev);
        };

        dump_regs(0x62, 0x00, 12, "CW2015");
        dump_regs(0x3C, 0x00, 16, "GC2145");
        dump_regs(0x3C, 0xF0, 8, "GC2145");

        // 写回读测试：确认摄像头寄存器是否真的可写（0xFE 是 GC2145 的页选择寄存器）
        {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = 0x3C,
                .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) == ESP_OK) {
                auto write_readback = [&](uint8_t reg, uint8_t val) {
                    uint8_t buf[2] = {reg, val};
                    esp_err_t w = i2c_master_transmit(dev, buf, 2, 100);
                    uint8_t rb = 0;
                    esp_err_t r = i2c_master_transmit_receive(dev, &reg, 1, &rb, 1, 100);
                    ESP_LOGW(TAG, "  GC2145 wr 0x%02X=0x%02X: w=%s rb=0x%02X (%s)",
                             reg, val, esp_err_to_name(w), rb, esp_err_to_name(r));
                };
                write_readback(0xFE, 0x02);
                write_readback(0xFE, 0x00);
                i2c_master_bus_rm_device(dev);
            }
        }

        // RESET 引脚有效性：低电平复位、高电平释放，对比两次的读数
        if (CAMERA_PIN_RESET != GPIO_NUM_NC) {
            gpio_set_level(CAMERA_PIN_RESET, 0);
            vTaskDelay(pdMS_TO_TICKS(20));
            read_reg(0x3C, 0xF0, 100000, "GC2145(reset low)");
            gpio_set_level(CAMERA_PIN_RESET, 1);
            vTaskDelay(pdMS_TO_TICKS(20));
            read_reg(0x3C, 0xF0, 100000, "GC2145(reset high)");
        }

        // 16 位寄存器地址读取，用于识别是否实际为 OV 系列传感器
        {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = 0x3C,
                .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) == ESP_OK) {
                for (uint16_t reg : {0x300A, 0x300B, 0x300C, 0x3107}) {
                    uint8_t addr16[2] = {(uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF)};
                    uint8_t val = 0;
                    esp_err_t ret = i2c_master_transmit_receive(dev, addr16, 2, &val, 1, 100);
                    ESP_LOGW(TAG, "  GC2145 16-bit reg 0x%04X: ret=%s val=0x%02X",
                             reg, esp_err_to_name(ret), val);
                }
                i2c_master_bus_rm_device(dev);
            }
        }

        // XCLK 频率扫描：确认模组要求的时钟频率（8-bit 分辨率下可精确调到 24MHz）
        for (uint32_t freq : {20000000u, 12000000u, 6000000u}) {
            if (ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_2, freq) == ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(50));
                ESP_LOGW(TAG, "  -- XCLK set to %lu Hz --", (unsigned long)freq);
                read_reg(0x3C, 0xF0, 100000, "GC2145");
            }
        }
        ledc_set_freq(LEDC_LOW_SPEED_MODE, LEDC_TIMER_2, 24000000);

        // 写寄存器后延时再读，排除 SCCB 时序问题
        {
            i2c_device_config_t dev_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = 0x3C,
                .scl_speed_hz = 100000,
            };
            i2c_master_dev_handle_t dev = nullptr;
            if (i2c_master_bus_add_device(i2c_bus_, &dev_cfg, &dev) == ESP_OK) {
                uint8_t reg = 0xF0, val = 0;
                esp_err_t ret = i2c_master_transmit(dev, &reg, 1, 100);
                if (ret == ESP_OK) {
                    vTaskDelay(pdMS_TO_TICKS(2));
                    ret = i2c_master_receive(dev, &val, 1, 100);
                }
                ESP_LOGW(TAG, "  GC2145 0xF0 stop+2ms+start: ret=%s val=0x%02X",
                         esp_err_to_name(ret), val);
                i2c_master_bus_rm_device(dev);
            }
        }

        // 关键测试：把摄像头 RESET 拉低后再读 CW2015，
        // 若 CW2015 恢复正常，说明摄像头在干扰共享的 SDA 总线
        if (CAMERA_PIN_RESET != GPIO_NUM_NC) {
            gpio_set_level(CAMERA_PIN_RESET, 0);
            vTaskDelay(pdMS_TO_TICKS(20));
            dump_regs(0x62, 0x00, 4, "CW2015(cam in reset)");
            gpio_set_level(CAMERA_PIN_RESET, 1);
        }

        if (xclk_on) {
            ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, 0);
        }
    }

    void ToggleCamera() {
        if (!camera_enabled_) {
            ESP_LOGI(TAG, "Powering on camera");
            PowerOnCamera();
            vTaskDelay(pdMS_TO_TICKS(100));
            static bool diagnosed = false;
            if (!diagnosed) {
                DiagnoseCameraI2c();
                diagnosed = true;
            }
            camera_ = CreateCamera();
            if (camera_ != nullptr && camera_->IsInitialized()) {
                camera_->SetHMirror(false);
                camera_enabled_ = true;
                ESP_LOGI(TAG, "Camera powered on");
            } else {
                ESP_LOGE(TAG, "Failed to initialize camera");
                delete camera_;
                camera_ = nullptr;
            }
        } else {
            ESP_LOGI(TAG, "Powering off camera");
            if (video_recording_) {
                ESP_LOGW(TAG, "Stopping video recording before powering off camera");
                StopVideoRecording();
            }
            if (camera_) {
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdelete-non-virtual-dtor"
                delete camera_;
#pragma GCC diagnostic pop
                camera_ = nullptr;
            }
            PowerOffCamera();
            camera_enabled_ = false;
            ESP_LOGI(TAG, "Camera powered off");
        }
        if (esp_eye_led_) {
            esp_eye_led_->SetCameraEnabled(camera_enabled_);
        }
    }

    std::string CapturePhoto() {
        if (!camera_enabled_ || !camera_) {
            ESP_LOGE(TAG, "Camera is not enabled");
            return "Camera is not enabled";
        }

        if (!camera_->Capture()) {
            ESP_LOGE(TAG, "Failed to capture frame");
            return "Failed to capture frame";
        }

        if (!MountSdCard()) {
            ESP_LOGE(TAG, "SD card is not available");
            return "SD card is not available";
        }

        std::string result;
        std::vector<uint8_t> jpeg_data;
        QueueHandle_t jpeg_queue = xQueueCreate(40, sizeof(JpegChunk));
        if (jpeg_queue == nullptr) {
            result = "Failed to create JPEG queue";
        } else {
            auto frame_data = const_cast<uint8_t*>(camera_->GetFrameData());
            auto frame_len = camera_->GetFrameLength();
            auto frame_width = camera_->GetFrameWidth();
            auto frame_height = camera_->GetFrameHeight();
            auto frame_format = camera_->GetFrameFormat();

            std::thread encoder_thread([&]() {
                bool ok = image_to_jpeg_cb(
                    frame_data, frame_len, frame_width, frame_height, frame_format, 80,
                    [](void* arg, size_t index, const void* data, size_t len) -> size_t {
                        auto queue = (QueueHandle_t)arg;
                        JpegChunk chunk = {.data = nullptr, .len = 0};
                        // 约定：index 0 且数据有效为 JPEG 数据，index 1 为结束信号
                        if (index == 0 && data != nullptr && len > 0) {
                            chunk.data = (uint8_t*)heap_caps_aligned_alloc(16, len, MALLOC_CAP_SPIRAM);
                            if (chunk.data != nullptr) {
                                memcpy(chunk.data, data, len);
                                chunk.len = len;
                            }
                        }
                        xQueueSend(queue, &chunk, portMAX_DELAY);
                        return len;
                    },
                    jpeg_queue);
                if (!ok) {
                    JpegChunk end_chunk = {.data = nullptr, .len = 0};
                    xQueueSend(jpeg_queue, &end_chunk, portMAX_DELAY);
                }
            });

            JpegChunk chunk;
            while (xQueueReceive(jpeg_queue, &chunk, portMAX_DELAY) == pdPASS) {
                if (chunk.data == nullptr) {
                    break;
                }
                jpeg_data.insert(jpeg_data.end(), chunk.data, chunk.data + chunk.len);
                heap_caps_free(chunk.data);
            }

            encoder_thread.join();
            vQueueDelete(jpeg_queue);

            if (jpeg_data.empty()) {
                result = "Failed to encode JPEG";
            } else {
                time_t now = time(nullptr);
                struct tm timeinfo;
                localtime_r(&now, &timeinfo);
                char filename[64];
                snprintf(filename, sizeof(filename), PHOTO_DIR "/photo_%04d%02d%02d_%02d%02d%02d.jpg",
                         timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                         timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);

                FILE* f = fopen(filename, "wb");
                if (f == nullptr) {
                    ESP_LOGE(TAG, "Failed to open file: %s", filename);
                    result = "Failed to save photo";
                } else {
                    fwrite(jpeg_data.data(), 1, jpeg_data.size(), f);
                    fclose(f);
                    ESP_LOGI(TAG, "Photo saved: %s (%d bytes)", filename, (int)jpeg_data.size());
                    result = std::string("Photo saved: ") + filename;
                }
            }
        }

        UnmountSdCard();
        return result;
    }

    std::string StartVideoRecording() {
        if (!camera_enabled_ || !camera_) {
            return "Camera is not enabled";
        }
        if (!MountSdCard()) {
            return "SD card is not available";
        }
        if (video_recording_) {
            return "Already recording video";
        }

        video_stop_flag_.store(false);
        video_recording_ = true;

        video_thread_ = std::thread([this]() {
            time_t now = time(nullptr);
            struct tm timeinfo;
            localtime_r(&now, &timeinfo);
            char filename[128];
            snprintf(filename, sizeof(filename), VIDEO_DIR "/video_%04d%02d%02d_%02d%02d%02d.mjpeg",
                     timeinfo.tm_year + 1900, timeinfo.tm_mon + 1, timeinfo.tm_mday,
                     timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);

            FILE* f = fopen(filename, "wb");
            if (f == nullptr) {
                ESP_LOGE(TAG, "Failed to open video file: %s", filename);
                video_recording_ = false;
                return;
            }

            int frame_count = 0;
            auto start_time = esp_timer_get_time();

            while (!video_stop_flag_.load()) {
                if (!camera_->Capture()) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }

                auto frame_data = const_cast<uint8_t*>(camera_->GetFrameData());
                auto frame_len = camera_->GetFrameLength();
                auto frame_width = camera_->GetFrameWidth();
                auto frame_height = camera_->GetFrameHeight();
                auto frame_format = camera_->GetFrameFormat();

                QueueHandle_t jpeg_queue = xQueueCreate(40, sizeof(JpegChunk));
                if (jpeg_queue == nullptr) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }

                std::vector<uint8_t> jpeg_data;
                std::thread encoder_thread([&]() {
                    bool ok = image_to_jpeg_cb(
                        frame_data, frame_len, frame_width, frame_height, frame_format, 75,
                        [](void* arg, size_t index, const void* data, size_t len) -> size_t {
                            auto queue = (QueueHandle_t)arg;
                            JpegChunk chunk = {.data = nullptr, .len = 0};
                            // 约定：index 0 且数据有效为 JPEG 数据，index 1 为结束信号
                            if (index == 0 && data != nullptr && len > 0) {
                                chunk.data = (uint8_t*)heap_caps_aligned_alloc(16, len, MALLOC_CAP_SPIRAM);
                                if (chunk.data != nullptr) {
                                    memcpy(chunk.data, data, len);
                                    chunk.len = len;
                                }
                            }
                            xQueueSend(queue, &chunk, portMAX_DELAY);
                            return len;
                        },
                        jpeg_queue);
                    if (!ok) {
                        JpegChunk end_chunk = {.data = nullptr, .len = 0};
                        xQueueSend(jpeg_queue, &end_chunk, portMAX_DELAY);
                    }
                });

                JpegChunk chunk;
                while (xQueueReceive(jpeg_queue, &chunk, portMAX_DELAY) == pdPASS) {
                    if (chunk.data == nullptr) break;
                    jpeg_data.insert(jpeg_data.end(), chunk.data, chunk.data + chunk.len);
                    heap_caps_free(chunk.data);
                }
                encoder_thread.join();
                vQueueDelete(jpeg_queue);

                if (!jpeg_data.empty()) {
                    fprintf(f, "--frame\r\n");
                    fprintf(f, "Content-Type: image/jpeg\r\n");
                    fprintf(f, "Content-Length: %d\r\n\r\n", (int)jpeg_data.size());
                    fwrite(jpeg_data.data(), 1, jpeg_data.size(), f);
                    fprintf(f, "\r\n");
                    fflush(f);
                    frame_count++;
                }

                int target_interval = std::max(100, (int)(1000 / 5));
                int sleep_ms = target_interval - (int)((esp_timer_get_time() - start_time) / 1000 % target_interval);
                if (sleep_ms > 0) {
                    vTaskDelay(pdMS_TO_TICKS(sleep_ms));
                }
            }

            fclose(f);
            auto duration = (esp_timer_get_time() - start_time) / 1000000;
            ESP_LOGI(TAG, "Video saved: %s (%d frames, %ld seconds)", filename, frame_count, duration);
            video_recording_ = false;
        });

        return "Video recording started";
    }

    std::string StopVideoRecording() {
        if (!video_recording_) {
            return "Not recording video";
        }
        video_stop_flag_.store(true);
        if (video_thread_.joinable()) {
            video_thread_.join();
        }
        UnmountSdCard();
        return "Video recording stopped";
    }

    void InitializeMcpTools() {
        auto& mcp_server = McpServer::GetInstance();

        mcp_server.AddTool("self.camera.enable",
            "开启摄像头，启动录像功能",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (!camera_enabled_) {
                    ToggleCamera();
                }
                return true;
            });

        mcp_server.AddTool("self.camera.disable",
            "关闭摄像头，停止录像",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (camera_enabled_) {
                    ToggleCamera();
                }
                return true;
            });

        mcp_server.AddTool("self.camera.toggle",
            "切换摄像头的开启/关闭状态",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                ToggleCamera();
                return camera_enabled_;
            });

        mcp_server.AddTool("self.get_camera_status",
            "获取摄像头状态，返回是否开启",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                return camera_enabled_ ? "enabled" : "disabled";
            });

        mcp_server.AddTool("self.camera.take_photo",
            "拍照并保存照片到TF卡，返回保存的文件路径",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (!camera_enabled_) {
                    ToggleCamera();
                    vTaskDelay(pdMS_TO_TICKS(2000));  // 等待摄像头就绪
                }
                auto* led = static_cast<EspEyeLed*>(GetLed());
                led->TurnOn(LED_PHOTO_BRIGHTNESS);
                vTaskDelay(pdMS_TO_TICKS(200));
                std::string result = CapturePhoto();
                led->OnStateChanged();
                return result;
            });

        mcp_server.AddTool("self.camera.start_recording",
            "开始录像，将连续拍摄的画面保存为MJPEG视频到TF卡",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                if (!camera_enabled_) {
                    ToggleCamera();
                    vTaskDelay(pdMS_TO_TICKS(2000));
                }
                std::string result = StartVideoRecording();
                return result;
            });

        mcp_server.AddTool("self.camera.stop_recording",
            "停止录像，保存视频文件",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                std::string result = StopVideoRecording();
                return result;
            });

        mcp_server.AddTool("self.get_recording_status",
            "获取录像状态，返回是否正在录像",
            PropertyList(),
            [this](const PropertyList&) -> ReturnValue {
                return video_recording_ ? "recording" : "idle";
            });
    }

public:
    CustomBoard() :
        boot_button_(BOOT_BUTTON_GPIO),
        power_button_(POWER_BUTTON_GPIO) {
        InitializeI2c();
        InitializeButtons();
        InitializeSdCard();
        InitializeMcpTools();
        uint64_t camera_gpio_mask = 0;
        auto add_camera_pin = [&camera_gpio_mask](int pin) {
            if (pin >= 0) {
                camera_gpio_mask |= (1ULL << pin);
            }
        };
        add_camera_pin(CAMERA_PIN_PWDN);
        add_camera_pin(CAMERA_PIN_RESET);
        if (camera_gpio_mask != 0) {
            gpio_config_t camera_gpio_conf = {
                .pin_bit_mask = camera_gpio_mask,
                .mode = GPIO_MODE_OUTPUT,
                .pull_up_en = GPIO_PULLUP_DISABLE,
                .pull_down_en = GPIO_PULLDOWN_DISABLE,
                .intr_type = GPIO_INTR_DISABLE,
            };
            gpio_config(&camera_gpio_conf);
        }
        PowerOffCamera();
    }

    virtual Led* GetLed() override {
        if (!esp_eye_led_) {
            esp_eye_led_ = new EspEyeLed(BUILTIN_LED_GPIO);
        }
        return esp_eye_led_;
    }

    virtual AudioCodec* GetAudioCodec() override {
        static EspGlassesAudioCodec audio_codec(
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_SPKR_I2S_GPIO_BCLK,
            AUDIO_SPKR_I2S_GPIO_LRCLK,
            AUDIO_SPKR_I2S_GPIO_DATA,
            AUDIO_MIC_I2S_GPIO_BCLK,
            AUDIO_MIC_I2S_GPIO_DATA,
            AUDIO_SPKR_EN_GPIO);
        return &audio_codec;
    }

    virtual Camera* GetCamera() override {
        return camera_;
    }

    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging) override {
        level = 100;
        charging = false;
        discharging = false;
        return true;
    }

    virtual void SetPowerSaveMode(bool enabled) override {
        WifiBoard::SetPowerSaveMode(enabled);
    }

    virtual SleepTimer* GetPowerSaveTimer() override {
        return nullptr;
    }
};

DECLARE_BOARD(CustomBoard);