#include "wifi_board.h"
#include "codecs/es8311_audio_codec.h"
#include "display/lcd_display.h"
#include "system_reset.h"
#include "application.h"
#include "button.h"
#include "nav_panel.h"
#include "config.h"

#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include "i2c_device.h"
#include <driver/i2c_master.h>
#include <driver/ledc.h>
#include <esp_lcd_panel_vendor.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>

#include <esp_timer.h>
#include "esp_io_expander_tca9554.h"

#include "axp2101.h"
#include "power_save_timer.h"

#include "esp_lcd_axs15231b.h"

#include "custom_lcd_display.h"

#include <esp_lcd_touch_ft5x06.h>

#include <esp_lvgl_port.h>
#include <lvgl.h>
#include "esp_video.h"

extern "C" void nav_notify_boot_xiaozhi(void);

#define TAG "waveshare_lcd_3_5b"

static i2c_master_dev_handle_t s_tp_raw_dev = nullptr;
static i2c_master_bus_handle_t g_nav_i2c_bus_export = nullptr;
extern "C" void* nav_board_i2c_bus_handle(void) { return (void*)g_nav_i2c_bus_export; }
static lv_indev_t* s_tp_lvgl_indev = nullptr;
static SemaphoreHandle_t s_tp_raw_mutex = nullptr;
static uint32_t s_t_i2c_ok = 0, s_t_i2c_err = 0, s_t_frames = 0;
static int s_t_lx = 0, s_t_ly = 0;

// 自定义 BOOT 按键状态机（绕开 iot_button 默认 180ms short_press_time 导致双击被拆成单击/吞掉的问题）
static volatile bool s_b_raw_down = false;
static std::function<void()> s_b_single_action = nullptr;
static void boot_custom_timer_cb(void* /*arg*/) {
    static bool prev_raw = false;
    static bool long_fired = false;
    static int64_t down_us = 0;
    static bool tap_pending = false;
    static int64_t first_up_us = 0;
    const int64_t now_us = esp_timer_get_time();
    bool raw = s_b_raw_down;
    if (raw && !prev_raw) {
        down_us = now_us;
        long_fired = false;
        ESP_LOGI("CustomBoard", "BOOT down");
    }
    if (raw && !long_fired && (now_us - down_us) >= 1000 * 1000) {
        long_fired = true;
        tap_pending = false; // 长按取消未决单击
        ESP_LOGI("CustomBoard", "BOOT custom LONG -> settings toggle");
        nav_settings_toggle();
    }
    if (!raw && prev_raw) {
        if (long_fired) {
            ESP_LOGI("CustomBoard", "BOOT release after LONG (no click)");
        } else {
            if (tap_pending) {
                if ((now_us - first_up_us) <= 450 * 1000) {
                    tap_pending = false;
                    ESP_LOGI("CustomBoard", "BOOT custom DOUBLE -> music toggle");
                    nav_music_toggle();
                } else {
                    // 上一次单击超时，先补发单击，再把本次记为新单击起点
                    if (s_b_single_action) s_b_single_action();
                    tap_pending = true;
                    first_up_us = now_us;
                }
            } else {
                tap_pending = true;
                first_up_us = now_us;
            }
        }
    } else if (tap_pending && !raw && (now_us - first_up_us) > 450 * 1000) {
        tap_pending = false;
        ESP_LOGI("CustomBoard", "BOOT custom SINGLE -> xiaozhi");
        if (s_b_single_action) s_b_single_action();
    }
    prev_raw = raw;
}

static const axs15231b_lcd_init_cmd_t lcd_init_cmds[] = {
    {0xBB, (uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5A, 0xA5}, 8, 0},
    {0xA0, (uint8_t[]){0xC0, 0x10, 0x00, 0x02, 0x00, 0x00, 0x04, 0x3F, 0x20, 0x05, 0x3F, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00}, 17, 0},
    {0xA2, (uint8_t[]){0x30, 0x3C, 0x24, 0x14, 0xD0, 0x20, 0xFF, 0xE0, 0x40, 0x19, 0x80, 0x80, 0x80, 0x20, 0xf9, 0x10, 0x02, 0xff, 0xff, 0xF0, 0x90, 0x01, 0x32, 0xA0, 0x91, 0xE0, 0x20, 0x7F, 0xFF, 0x00, 0x5A}, 31, 0},
    {0xD0, (uint8_t[]){0xE0, 0x40, 0x51, 0x24, 0x08, 0x05, 0x10, 0x01, 0x20, 0x15, 0x42, 0xC2, 0x22, 0x22, 0xAA, 0x03, 0x10, 0x12, 0x60, 0x14, 0x1E, 0x51, 0x15, 0x00, 0x8A, 0x20, 0x00, 0x03, 0x3A, 0x12}, 30, 0},
    {0xA3, (uint8_t[]){0xA0, 0x06, 0xAa, 0x00, 0x08, 0x02, 0x0A, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x55, 0x55}, 22, 0},
    {0xC1, (uint8_t[]){0x31, 0x04, 0x02, 0x02, 0x71, 0x05, 0x24, 0x55, 0x02, 0x00, 0x41, 0x00, 0x53, 0xFF, 0xFF, 0xFF, 0x4F, 0x52, 0x00, 0x4F, 0x52, 0x00, 0x45, 0x3B, 0x0B, 0x02, 0x0d, 0x00, 0xFF, 0x40}, 30, 0},
    {0xC3, (uint8_t[]){0x00, 0x00, 0x00, 0x50, 0x03, 0x00, 0x00, 0x00, 0x01, 0x80, 0x01}, 11, 0},
    {0xC4, (uint8_t[]){0x00, 0x24, 0x33, 0x80, 0x00, 0xea, 0x64, 0x32, 0xC8, 0x64, 0xC8, 0x32, 0x90, 0x90, 0x11, 0x06, 0xDC, 0xFA, 0x00, 0x00, 0x80, 0xFE, 0x10, 0x10, 0x00, 0x0A, 0x0A, 0x44, 0x50}, 29, 0},
    {0xC5, (uint8_t[]){0x18, 0x00, 0x00, 0x03, 0xFE, 0x3A, 0x4A, 0x20, 0x30, 0x10, 0x88, 0xDE, 0x0D, 0x08, 0x0F, 0x0F, 0x01, 0x3A, 0x4A, 0x20, 0x10, 0x10, 0x00}, 23, 0},
    {0xC6, (uint8_t[]){0x05, 0x0A, 0x05, 0x0A, 0x00, 0xE0, 0x2E, 0x0B, 0x12, 0x22, 0x12, 0x22, 0x01, 0x03, 0x00, 0x3F, 0x6A, 0x18, 0xC8, 0x22}, 20, 0},
    {0xC7, (uint8_t[]){0x50, 0x32, 0x28, 0x00, 0xa2, 0x80, 0x8f, 0x00, 0x80, 0xff, 0x07, 0x11, 0x9c, 0x67, 0xff, 0x24, 0x0c, 0x0d, 0x0e, 0x0f}, 20, 0},
    {0xC9, (uint8_t[]){0x33, 0x44, 0x44, 0x01}, 4, 0},
    {0xCF, (uint8_t[]){0x2C, 0x1E, 0x88, 0x58, 0x13, 0x18, 0x56, 0x18, 0x1E, 0x68, 0x88, 0x00, 0x65, 0x09, 0x22, 0xC4, 0x0C, 0x77, 0x22, 0x44, 0xAA, 0x55, 0x08, 0x08, 0x12, 0xA0, 0x08}, 27, 0},
    {0xD5, (uint8_t[]){0x40, 0x8E, 0x8D, 0x01, 0x35, 0x04, 0x92, 0x74, 0x04, 0x92, 0x74, 0x04, 0x08, 0x6A, 0x04, 0x46, 0x03, 0x03, 0x03, 0x03, 0x82, 0x01, 0x03, 0x00, 0xE0, 0x51, 0xA1, 0x00, 0x00, 0x00}, 30, 0},
    {0xD6, (uint8_t[]){0x10, 0x32, 0x54, 0x76, 0x98, 0xBA, 0xDC, 0xFE, 0x93, 0x00, 0x01, 0x83, 0x07, 0x07, 0x00, 0x07, 0x07, 0x00, 0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x84, 0x00, 0x20, 0x01, 0x00}, 30, 0},
    {0xD7, (uint8_t[]){0x03, 0x01, 0x0b, 0x09, 0x0f, 0x0d, 0x1E, 0x1F, 0x18, 0x1d, 0x1f, 0x19, 0x40, 0x8E, 0x04, 0x00, 0x20, 0xA0, 0x1F}, 19, 0},
    {0xD8, (uint8_t[]){0x02, 0x00, 0x0a, 0x08, 0x0e, 0x0c, 0x1E, 0x1F, 0x18, 0x1d, 0x1f, 0x19}, 12, 0},
    {0xD9, (uint8_t[]){0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F}, 12, 0},
    {0xDD, (uint8_t[]){0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F}, 12, 0},
    {0xDF, (uint8_t[]){0x44, 0x73, 0x4B, 0x69, 0x00, 0x0A, 0x02, 0x90}, 8, 0},
    {0xE0, (uint8_t[]){0x3B, 0x28, 0x10, 0x16, 0x0c, 0x06, 0x11, 0x28, 0x5c, 0x21, 0x0D, 0x35, 0x13, 0x2C, 0x33, 0x28, 0x0D}, 17, 0},
    {0xE1, (uint8_t[]){0x37, 0x28, 0x10, 0x16, 0x0b, 0x06, 0x11, 0x28, 0x5C, 0x21, 0x0D, 0x35, 0x14, 0x2C, 0x33, 0x28, 0x0F}, 17, 0},
    {0xE2, (uint8_t[]){0x3B, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x35, 0x44, 0x32, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0D}, 17, 0},
    {0xE3, (uint8_t[]){0x37, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x35, 0x44, 0x32, 0x0C, 0x14, 0x14, 0x36, 0x32, 0x2F, 0x0F}, 17, 0},
    {0xE4, (uint8_t[]){0x3B, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x39, 0x44, 0x2E, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0D}, 17, 0},
    {0xE5, (uint8_t[]){0x37, 0x07, 0x12, 0x18, 0x0E, 0x0D, 0x17, 0x39, 0x44, 0x2E, 0x0C, 0x14, 0x14, 0x36, 0x3A, 0x2F, 0x0F}, 17, 0},
    {0xA4, (uint8_t[]){0x85, 0x85, 0x95, 0x82, 0xAF, 0xAA, 0xAA, 0x80, 0x10, 0x30, 0x40, 0x40, 0x20, 0xFF, 0x60, 0x30}, 16, 0},
    {0xA4, (uint8_t[]){0x85, 0x85, 0x95, 0x85}, 4, 0},
    {0xBB, (uint8_t[]){0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, 8, 0},
    {0x13, (uint8_t[]){0x00}, 0, 0},
    {0x11, (uint8_t[]){0x00}, 0, 120},
    {0x2C, (uint8_t[]){0x00, 0x00, 0x00, 0x00}, 4, 0},
    {0x2a, (uint8_t[]){0x00, 0x00, 0x01, 0x3f}, 4, 0},
    {0x2b, (uint8_t[]){0x00, 0x00, 0x01, 0xdf}, 4, 0}};

class Pmic : public Axp2101 {
    public:
        Pmic(i2c_master_bus_handle_t i2c_bus, uint8_t addr) : Axp2101(i2c_bus, addr) {
            WriteReg(0x22, 0b110); // PWRON > OFFLEVEL as POWEROFF Source enable
            WriteReg(0x27, 0x10);  // hold 4s to power off
    
            // Disable All DCs but DC1
            WriteReg(0x80, 0x01);
            // Disable All LDOs
            WriteReg(0x90, 0x00);
            WriteReg(0x91, 0x00);
    
            // Set DC1 to 3.3V
            WriteReg(0x82, (3300 - 1500) / 100);
    
            // Set ALDO1 to 3.3V
            WriteReg(0x92, (3300 - 500) / 100);

            WriteReg(0x96, (1500 - 500) / 100);
            WriteReg(0x97, (2800 - 500) / 100);
    
            // Enable ALDO1 BLDO1 BLDO2 
            WriteReg(0x90, 0x31);
        
            WriteReg(0x64, 0x02); // CV charger voltage setting to 4.1V
            
            WriteReg(0x61, 0x02); // set Main battery precharge current to 50mA
            WriteReg(0x62, 0x08); // set Main battery charger current to 400mA ( 0x08-200mA, 0x09-300mA, 0x0A-400mA )
            WriteReg(0x63, 0x01); // set Main battery term charge current to 25mA
        }
    };

extern "C" void nav_diag_mark(int step, uint32_t arg);

class CustomBoard : public WifiBoard {
private:
    Button boot_button_;
    Pmic* pmic_ = nullptr;
    i2c_master_bus_handle_t i2c_bus_;
    esp_io_expander_handle_t io_expander = NULL;
    LcdDisplay* display_;
    PowerSaveTimer* power_save_timer_;
    EspVideo* camera_;

    void InitializePowerSaveTimer() {
        power_save_timer_ = new PowerSaveTimer(-1, 60, 300);
        power_save_timer_->OnEnterSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(true);
            GetBacklight()->SetBrightness(20);
        });
        power_save_timer_->OnExitSleepMode([this]() {
            GetDisplay()->SetPowerSaveMode(false);
            GetBacklight()->RestoreBrightness();
        });
        power_save_timer_->OnShutdownRequest([this]() {
            pmic_->PowerOff();
        });
        power_save_timer_->SetEnabled(true);
    }

    void InitializeI2c() {
        // Initialize I2C peripheral
        i2c_master_bus_config_t i2c_bus_cfg = {
            .i2c_port = (i2c_port_t)I2C_NUM_0,
            .sda_io_num = AUDIO_CODEC_I2C_SDA_PIN,
            .scl_io_num = AUDIO_CODEC_I2C_SCL_PIN,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = 0,
            .flags = {
                .enable_internal_pullup = 1,
            },
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_cfg, &i2c_bus_));
        g_nav_i2c_bus_export = i2c_bus_;
    }
    
    void InitializeTca9554(void)
    {
        esp_err_t ret = esp_io_expander_new_i2c_tca9554(i2c_bus_, ESP_IO_EXPANDER_I2C_TCA9554_ADDRESS_000, &io_expander);
        if(ret != ESP_OK)
        ESP_LOGE(TAG, "TCA9554 create returned error");        
        ret = esp_io_expander_set_dir(io_expander,
            IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1 | IO_EXPANDER_PIN_NUM_7,
            IO_EXPANDER_OUTPUT);
        ESP_ERROR_CHECK(ret);
        vTaskDelay(pdMS_TO_TICKS(100));
        ret = esp_io_expander_set_level(io_expander, IO_EXPANDER_PIN_NUM_0 | IO_EXPANDER_PIN_NUM_1, 0);
        ESP_ERROR_CHECK(ret);
        vTaskDelay(pdMS_TO_TICKS(100));
        // EXIO1: LCD reset; EXIO7: NS4150B power amplifier enable.
        ret = esp_io_expander_set_level(io_expander,
            IO_EXPANDER_PIN_NUM_1 | IO_EXPANDER_PIN_NUM_7, 1);
        ESP_ERROR_CHECK(ret);
    }

    void InitializeAxp2101() {
        ESP_LOGI(TAG, "Init AXP2101");
        pmic_ = new Pmic(i2c_bus_, 0x34);
    }

    void InitializeSpi() {
        ESP_LOGI(TAG, "Initialize QSPI bus");
        spi_bus_config_t buscfg = {};
        buscfg.data0_io_num = DISPLAY_DATA0_PIN;
        buscfg.data1_io_num = DISPLAY_DATA1_PIN;
        buscfg.data2_io_num = DISPLAY_DATA2_PIN;
        buscfg.data3_io_num = DISPLAY_DATA3_PIN;
        buscfg.sclk_io_num = DISPLAY_CLK_PIN;
        buscfg.max_transfer_sz = DISPLAY_TRANS_SIZE * sizeof(uint16_t);
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    }

    void InitializeCamera() {
        static esp_cam_ctlr_dvp_pin_config_t dvp_pin_config = {
            .data_width = CAM_CTLR_DATA_WIDTH_8,
            .data_io = {
                [0] = CAM_PIN_D0,
                [1] = CAM_PIN_D1,
                [2] = CAM_PIN_D2,
                [3] = CAM_PIN_D3,
                [4] = CAM_PIN_D4,
                [5] = CAM_PIN_D5,
                [6] = CAM_PIN_D6,
                [7] = CAM_PIN_D7,
            },
            .vsync_io = CAM_PIN_VSYNC,
            .de_io = CAM_PIN_HREF,
            .pclk_io = CAM_PIN_PCLK,
            .xclk_io = CAM_PIN_XCLK,
        };

        esp_video_init_sccb_config_t sccb_config = {
            .init_sccb = false,  // 不初始化新的 SCCB，使用现有的 I2C 总线
            .i2c_handle = i2c_bus_,  // 使用现有的 I2C 总线句柄
            .freq = 100000,  // 100kHz
        };

        esp_video_init_dvp_config_t dvp_config = {
            .sccb_config = sccb_config,
            .reset_pin = CAM_PIN_RESET,
            .pwdn_pin = CAM_PIN_PWDN,
            .dvp_pin = dvp_pin_config,
            .xclk_freq = 12000000,
        };

        esp_video_init_config_t video_config = {
            .dvp = &dvp_config,
        };

        camera_ = new EspVideo(video_config);
        
    }

    void InitializeLcdDisplay() {
        esp_lcd_panel_io_handle_t panel_io = nullptr;
        esp_lcd_panel_handle_t panel = nullptr;
        // 液晶屏控制IO初始化
        ESP_LOGI(TAG, "Install panel IO");
        esp_lcd_panel_io_spi_config_t io_config = {};
        io_config.cs_gpio_num = DISPLAY_CS_PIN;
        io_config.dc_gpio_num = GPIO_NUM_NC;
        io_config.spi_mode = 3;
        io_config.pclk_hz = 40 * 1000 * 1000;
        io_config.trans_queue_depth = 10;
        io_config.lcd_cmd_bits = 32;
        io_config.lcd_param_bits = 8;
        io_config.flags.quad_mode = true;
        ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI2_HOST, &io_config, &panel_io));

        // 初始化液晶屏驱动芯片
        ESP_LOGI(TAG, "Install LCD driver");
        const axs15231b_vendor_config_t vendor_config = {
            .init_cmds = lcd_init_cmds, // Uncomment these line if use custom initialization commands
            .init_cmds_size = sizeof(lcd_init_cmds) / sizeof(lcd_init_cmds[0]),
            .flags = {
                .use_qspi_interface = 1,
            },
        };
        esp_lcd_panel_dev_config_t panel_config = {};
        panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
        panel_config.bits_per_pixel = 16;
        panel_config.reset_gpio_num = DISPLAY_RST_PIN;
        panel_config.vendor_config = (void *)&vendor_config;
        esp_lcd_new_panel_axs15231b(panel_io, &panel_config, &panel);

        esp_lcd_panel_reset(panel);
 
        esp_lcd_panel_init(panel);
        esp_lcd_panel_invert_color(panel, DISPLAY_INVERT_COLOR);
        // esp_lcd_panel_disp_on_off(panel, false);
        esp_lcd_panel_swap_xy(panel, DISPLAY_SWAP_XY);
        esp_lcd_panel_mirror(panel, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y);

        display_ = new CustomLcdDisplay(panel_io, panel,
                                    DISPLAY_WIDTH, DISPLAY_HEIGHT, DISPLAY_OFFSET_X, DISPLAY_OFFSET_Y, DISPLAY_MIRROR_X, DISPLAY_MIRROR_Y, DISPLAY_SWAP_XY);
    }

    void InitializeButtons() {
        boot_button_.OnPressDown([]() { s_b_raw_down = true; });
        boot_button_.OnPressUp([]() { s_b_raw_down = false; });
        // 不注册 OnLongPress / OnClick / OnDoubleClick，全部由 20ms esp_timer 上的自定义状态机判定
        s_b_single_action = [this]() {
            nav_notify_boot_xiaozhi();
            auto& app = Application::GetInstance();
            if (app.GetDeviceState() == kDeviceStateStarting) {
                EnterWifiConfigMode();
                return;
            }
            app.ToggleChatState();
        };
        const esp_timer_create_args_t targs = {
            .callback = boot_custom_timer_cb,
            .arg = nullptr,
            .dispatch_method = ESP_TIMER_TASK,
            .name = "boot_custom",
            .skip_unhandled_events = true,
        };
        esp_timer_handle_t th = nullptr;
        if (esp_timer_create(&targs, &th) == ESP_OK && th) {
            esp_timer_start_periodic(th, 20 * 1000);
        }
        ESP_LOGI(TAG, "BOOT custom timing initialized: single=Xiaozhi, double(<=450ms)=music, long(1s)=settings");
    }

    static void on_raw_indev_read(lv_indev_t* /*indev*/, lv_indev_data_t* data);

    void InitializeTouch()
    {
        // 官方新版工厂 BSP 结论：AXS15231B 只能用 i2c_master_transmit_receive 原子连读；
        // 旧 esp_lcd_touch_axs15231b 驱动分开发写/读会在总线上持续报 I2C write failed 并抢占触摸状态机。
        // 因此这里彻底移除旧 esp_lcd_touch 设备，只保留唯一一个原生 I2C 设备句柄 + 自建 LVGL indev。
        i2c_device_config_t raw_tp_cfg = {};
        raw_tp_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        raw_tp_cfg.device_address = 0x3B;
        raw_tp_cfg.scl_speed_hz = 400 * 1000;
        if (i2c_master_bus_add_device(i2c_bus_, &raw_tp_cfg, &s_tp_raw_dev) != ESP_OK) {
            s_tp_raw_dev = nullptr;
        }
        s_tp_raw_mutex = xSemaphoreCreateMutex();

        if (lvgl_port_lock(500)) {
            s_tp_lvgl_indev = lv_indev_create();
            if (s_tp_lvgl_indev) {
                lv_indev_set_type(s_tp_lvgl_indev, LV_INDEV_TYPE_POINTER);
                lv_indev_set_read_cb(s_tp_lvgl_indev, &CustomBoard::on_raw_indev_read);
                lv_indev_set_disp(s_tp_lvgl_indev, lv_display_get_default());
            }
            lvgl_port_unlock();
        }
        ESP_LOGI(TAG, "Touch panel initialized (single-owner raw AXS15231B @0x3B, raw dev=%p)", s_tp_raw_dev);
    }
public:
    CustomBoard() :
        boot_button_(BOOT_BUTTON_GPIO, false, 5000) {
        
        nav_diag_mark(150, 0);
        InitializeI2c();
        InitializeTca9554();

        InitializeAxp2101();
#if PMIC_ENABLE  
        InitializePowerSaveTimer();
#endif
        InitializeSpi();
        nav_diag_mark(151, 0);
        InitializeLcdDisplay();
        nav_diag_mark(152, 0);
#if TOUCH_ENABLE  
        InitializeTouch();
#endif
        nav_diag_mark(153, 0);
        InitializeButtons();
        nav_diag_mark(154, 0);
        InitializeCamera();
        nav_diag_mark(155, 0);
        GetBacklight()->RestoreBrightness();
    }

    virtual AudioCodec* GetAudioCodec() override {
        static Es8311AudioCodec audio_codec(i2c_bus_, I2C_NUM_0, AUDIO_INPUT_SAMPLE_RATE, AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK, AUDIO_I2S_GPIO_BCLK, AUDIO_I2S_GPIO_WS, AUDIO_I2S_GPIO_DOUT, AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN, AUDIO_CODEC_ES8311_ADDR);
        return &audio_codec;
    }

    virtual Display* GetDisplay() override {
        return display_;
    }
    
    virtual Backlight* GetBacklight() override {
        static PwmBacklight backlight(DISPLAY_BACKLIGHT_PIN, DISPLAY_BACKLIGHT_OUTPUT_INVERT);
        return &backlight;
    }
    virtual Camera* GetCamera() override {
        return camera_;
    }

#if PMIC_ENABLE
    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging) override {
        static bool last_discharging = false;
        charging = pmic_->IsCharging();
        discharging = pmic_->IsDischarging();
        if (discharging != last_discharging) {
            power_save_timer_->SetEnabled(discharging);
            last_discharging = discharging;
        }
#else
    i2c_master_dev_handle_t axpSafeDev() {
        static i2c_master_dev_handle_t s_axp_dev = nullptr;
        if (s_axp_dev == nullptr && i2c_bus_ != nullptr) {
            i2c_device_config_t cfg = {};
            cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            cfg.device_address = 0x34;
            cfg.scl_speed_hz = 100000;
            if (i2c_master_bus_add_device(i2c_bus_, &cfg, &s_axp_dev) != ESP_OK) {
                s_axp_dev = nullptr;
            }
        }
        return s_axp_dev;
    }

    bool readAxpRegSafe(uint8_t reg, uint8_t& val) {
        i2c_master_dev_handle_t h = axpSafeDev();
        if (h == nullptr) return false;
        if (i2c_master_transmit_receive(h, &reg, 1, &val, 1, 50) != ESP_OK) return false;
        return true;
    }

    bool writeAxpRegSafe(uint8_t reg, uint8_t val) {
        i2c_master_dev_handle_t h = axpSafeDev();
        if (h == nullptr) return false;
        uint8_t b[2] = {reg, val};
        return (i2c_master_transmit(h, b, 2, 50) == ESP_OK);
    }

    virtual bool GetBatteryLevel(int &level, bool& charging, bool& discharging) override {
        uint8_t st = 0, pct = 0, vh = 0, vl = 0, adc = 0;
        if (!readAxpRegSafe(0x01, st)) return false;
        charging = ((st & 0x60) >> 5) == 1;
        discharging = ((st & 0x60) >> 5) == 2;
        if (readAxpRegSafe(0x30, adc) && (adc & 0x01) == 0) {
            writeAxpRegSafe(0x30, adc | 0x01);
        }
        int lvl = -1;
        if (readAxpRegSafe(0xA4, pct) && pct <= 100) lvl = (int)pct;
        if ((lvl <= 0 || lvl > 100) && readAxpRegSafe(0x34, vh) && readAxpRegSafe(0x35, vl)) {
            int mv = (((int)vh & 0x3F) << 8) | (int)vl;
            if (mv > 1500 && mv < 5000) {
                int est = (mv - 3300) * 100 / (4200 - 3300);
                if (est < 0) est = 0;
                if (est > 100) est = 100;
                lvl = est;
            }
        }
        if (lvl < 0) return false;
        level = lvl;
        return true;
    }
#endif

        level = pmic_->GetBatteryLevel();
        return true;
    }

    virtual void SetPowerSaveLevel(PowerSaveLevel level) override {
        if (level != PowerSaveLevel::LOW_POWER) {
            power_save_timer_->WakeUp();
        }
        WifiBoard::SetPowerSaveLevel(level);
    }
#endif
};

DECLARE_BOARD(CustomBoard);

// 供导航覆盖层读取多点触摸（返回原始触摸坐标，基于屏幕横屏坐标系 0..479 x 0..319）
static int touch_fetch_now(int16_t* xs, int16_t* ys, int max_pts)
{
    if (!s_tp_raw_dev) return 0;
    uint8_t data[14] = {0};
    const uint8_t read_cmd[11] = {0xb5, 0xab, 0xa5, 0x5a, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x00};
    esp_err_t err = i2c_master_transmit_receive(s_tp_raw_dev, read_cmd, 11, data, 14, 80);
    if (err != ESP_OK) { s_t_i2c_err++; return 0; }
    s_t_i2c_ok++;
    // 官方新版工厂 BSP 校验规则：event==1 表示抬起无效；点数 1..2；坐标在 320x480 原生面板内
    if (data[0] == 0xff || data[1] == 0 || data[1] > 2) return 0;
    int cnt = data[1];
    int out = 0;
    for (int i = 0; i < cnt && out < max_pts && out < 5; i++) {
        uint8_t ev = (data[6 * i + 2] >> 6) & 0x03;
        if (ev == 1) continue;
        int rx = ((data[6 * i + 2] & 0x0F) << 8) | data[6 * i + 3];
        int ry = ((data[6 * i + 4] & 0x0F) << 8) | data[6 * i + 5];
        if (rx >= 320 || ry >= 480) continue;
        xs[out] = (int16_t)rx;
        ys[out] = (int16_t)ry;
        out++;
    }
    if (out > 0) {
        s_t_frames++;
        s_t_lx = xs[0]; s_t_ly = ys[0];
    }
    return out;
}

// 25ms 共享缓存：LVGL indev 与 touch_poll 共享同一次采样，杜绝同一线程/多任务重复打 I2C
static int touch_read_cached(int16_t* xs, int16_t* ys, int max_pts)
{
    static int16_t cx[5] = {0}, cy[5] = {0};
    static int cn = 0;
    static int64_t c_us = 0;
    if (max_pts <= 0) return 0;
    if (max_pts > 5) max_pts = 5;
    if (s_tp_raw_mutex && xSemaphoreTake(s_tp_raw_mutex, pdMS_TO_TICKS(15)) == pdTRUE) {
        int64_t now_us = esp_timer_get_time();
        if (now_us - c_us < 25000) {
            xSemaphoreGive(s_tp_raw_mutex);
        } else {
            cn = touch_fetch_now(cx, cy, 5);
            c_us = esp_timer_get_time();
            xSemaphoreGive(s_tp_raw_mutex);
        }
    } else {
        return 0;
    }
    int out = cn < max_pts ? cn : max_pts;
    for (int i = 0; i < out; i++) { xs[i] = cx[i]; ys[i] = cy[i]; }
    return out;
}

int waveshare_3_5b_touch_points(int16_t* xs, int16_t* ys, int max_pts)
{
    return touch_read_cached(xs, ys, max_pts);
}

void waveshare_3_5b_touch_stats(uint32_t* ok, uint32_t* err, uint32_t* frames, int* lx, int* ly)
{
    if (ok) *ok = s_t_i2c_ok;
    if (err) *err = s_t_i2c_err;
    if (frames) *frames = s_t_frames;
    if (lx) *lx = s_t_lx;
    if (ly) *ly = s_t_ly;
}

void CustomBoard::on_raw_indev_read(lv_indev_t* /*indev*/, lv_indev_data_t* data)
{
    data->continue_reading = false;
    int16_t rx[5] = {0}, ry[5] = {0};
    int n = touch_read_cached(rx, ry, 5);
    if (n <= 0) {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }
    lv_display_t* disp = lv_display_get_default();
    int32_t hr = disp ? lv_display_get_horizontal_resolution(disp) : 480;
    int32_t vr = disp ? lv_display_get_vertical_resolution(disp) : 320;
    int px, py;
    if (hr == 320 && vr == 480) {
        px = rx[0]; py = ry[0];
    } else {
        // 与 custom_lcd_display.cc 横屏 LV_DISPLAY_ROTATION_90 互逆：LVGL(px,py) -> RAM(319-py, px)
        px = ry[0]; py = 319 - rx[0];
    }
    if (px < 0) px = 0;
    if (py < 0) py = 0;
    if (px > hr - 1) px = hr - 1;
    if (py > vr - 1) py = vr - 1;
    data->point.x = (lv_coord_t)px;
    data->point.y = (lv_coord_t)py;
    data->state = LV_INDEV_STATE_PRESSED;
}

void waveshare_3_5b_set_lvgl_touch_enabled(bool en)
{
    if (s_tp_lvgl_indev) lv_indev_enable(s_tp_lvgl_indev, en);
}
