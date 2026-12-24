#include <esp_log.h>
#include <esp_err.h>
#include <nvs.h>
#include <nvs_flash.h>
#include <driver/gpio.h>
#include <esp_event.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "application.h"
#include "nav_panel.h"

#define TAG "main"
#include "esp_partition.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include <string.h>

// ---- 不开串口诊断黑匣子 v2：每条 mark 直接顺序写入 assets 末端空闲扇区 (0xFC0000)，崩溃复位不丢 ----
static const esp_partition_t* s_diag_part = nullptr;
static volatile uint32_t s_diag_fpos = 32;
static portMUX_TYPE s_diag_lock = portMUX_INITIALIZER_UNLOCKED;

extern "C" void nav_diag_mark(int step, uint32_t arg) {
    if (!s_diag_part) return;
    uint32_t rec[3];
    rec[0] = 0xA5000000u | ((uint32_t)step & 0xFFFFu);
    rec[1] = arg;
    rec[2] = (uint32_t)esp_log_timestamp();
    portENTER_CRITICAL(&s_diag_lock);
    uint32_t pos = s_diag_fpos;
    if (pos + 12 <= 4000) s_diag_fpos = pos + 12;
    else pos = 0;
    portEXIT_CRITICAL(&s_diag_lock);
    if (pos) esp_partition_write(s_diag_part, 0x4C0000 + pos, rec, 12);
}

static volatile int s_boot_reached_run = 0;

static void boot_hang_watchdog_task(void* arg) {
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(15000));
    if (!s_boot_reached_run) {
        nav_diag_mark(200, (uint32_t)esp_log_timestamp());
        vTaskDelay(pdMS_TO_TICKS(200));
        abort();
    }
    vTaskDelete(NULL);
}

extern "C" void app_main(void)
{
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "assets");
    if (it) { s_diag_part = esp_partition_get(it); esp_partition_iterator_release(it); }
    if (s_diag_part) {
        if (esp_partition_erase_range(s_diag_part, 0x4C0000, 0x1000) == ESP_OK) {
            uint32_t hdr[4] = {0xDB620001u, (uint32_t)esp_reset_reason(), (uint32_t)esp_get_free_internal_heap_size(), 0};
            esp_partition_write(s_diag_part, 0x4C0000, hdr, sizeof(hdr));
            s_diag_fpos = 32;
        }
    }
    nav_diag_mark(10, (uint32_t)esp_reset_reason());

    // Initialize NVS flash for WiFi configuration
    nav_diag_mark(14, 0);
    esp_err_t ret = nvs_flash_init();
    nav_diag_mark(15, (uint32_t)ret);
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    xTaskCreate(boot_hang_watchdog_task, "boot_wdt_diag", 4096, nullptr, 24, nullptr);

    // Initialize and run the application
    auto& app = Application::GetInstance();
    nav_diag_mark(11, 0);
    app.Initialize();
    nav_diag_mark(12, 0);
    nav_panel_init();   // 导航覆盖层：8080 接收手机推送 + LVGL 导航页
    nav_diag_mark(13, 0);
    s_boot_reached_run = 1;
    nav_diag_mark(16, 0);
    app.Run();  // This function runs the main event loop and never returns
}
