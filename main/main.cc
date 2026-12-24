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

// ---- 不开串口诊断黑匣子：RTC RAM 记录轨迹，写入 assets 分区末端空闲扇区 (0xFC0000) ----
struct DiagSnap {
    uint32_t magic;         // 0xDB610001
    uint32_t boot_id;
    uint32_t boot_reason;   // esp_reset_reason() of this boot
    uint32_t prev_last_rec; // 上一次复位前最后一条 (step<<16)|arg
    uint32_t prev_last_ms;
    uint32_t seq;           // 本次启动累计 mark 数
    uint32_t heap_int;      // 内部剩余堆
    uint32_t reserved;
    uint32_t rec[64];       // 32 条按时间顺序的 (step<<16)|arg, ms
};

RTC_NOINIT_ATTR static uint32_t s_diag_magic;
RTC_NOINIT_ATTR static uint32_t s_diag_boot_id;
RTC_NOINIT_ATTR static uint32_t s_diag_seq;
RTC_NOINIT_ATTR static uint32_t s_diag_rec[64];
static uint32_t s_boot_reason = 0;
static const esp_partition_t* s_diag_part = nullptr;

static void nav_diag_flush(void) {
    if (!s_diag_part) return;
    DiagSnap sn;
    memset(&sn, 0, sizeof(sn));
    sn.magic = 0xDB610001u;
    sn.boot_id = (s_diag_magic == 0xD1A60000u) ? s_diag_boot_id : 0;
    sn.boot_reason = s_boot_reason;
    // 前一次启动的最后一条记录（app_main 里递增 boot_id 前保留在 rec 头部之外？直接记录 seq 起点）
    sn.seq = (s_diag_magic == 0xD1A60000u) ? s_diag_seq : 0;
    sn.heap_int = (uint32_t)esp_get_free_internal_heap_size();
    uint32_t start = (sn.seq > 32) ? (sn.seq - 32) : 0;
    for (int i = 0; i < 32; i++) {
        uint32_t idx = start + (uint32_t)i;
        if (idx >= sn.seq) break;
        sn.rec[i * 2] = s_diag_rec[idx * 2];
        sn.rec[i * 2 + 1] = s_diag_rec[idx * 2 + 1];
    }
    if (esp_partition_erase_range(s_diag_part, 0x4C0000, 0x1000) == ESP_OK) {
        esp_partition_write(s_diag_part, 0x4C0000, &sn, sizeof(sn));
    }
}

extern "C" void nav_diag_mark(int step, uint32_t arg) {
    if (s_diag_magic != 0xD1A60000u) {
        s_diag_magic = 0xD1A60000u;
        s_diag_seq = 0;
        s_diag_rec[126] = 0;
        s_diag_rec[127] = 0;
    }
    if (s_diag_seq < 0xFFFFFFF0u) {
        uint32_t slot = s_diag_seq % 32u;
        s_diag_rec[slot * 2] = ((uint32_t)step << 16) | (arg & 0xFFFFu);
        s_diag_rec[slot * 2 + 1] = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        s_diag_seq++;
    }
}

static void diag_flush_task(void*) {
    while (true) {
        nav_diag_flush();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}


extern "C" void app_main(void)
{
    // 保存上次复位前最后轨迹
    uint32_t prev_magic = s_diag_magic;
    uint32_t prev_seq = s_diag_seq;
    uint32_t prev_rec[64];
    memcpy(prev_rec, s_diag_rec, sizeof(prev_rec));
    s_boot_reason = (uint32_t)esp_reset_reason();

    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "assets");
    if (it) { s_diag_part = esp_partition_get(it); esp_partition_iterator_release(it); }
    if (s_diag_part) {
        DiagSnap sn;
        memset(&sn, 0, sizeof(sn));
        sn.magic = 0xDB610001u;
        sn.boot_id = 999999;
        sn.boot_reason = s_boot_reason;
        sn.prev_last_rec = (prev_magic == 0xD1A60000u && prev_seq > 0) ? prev_rec[((prev_seq - 1) % 32u) * 2] : 0;
        sn.prev_last_ms = (prev_magic == 0xD1A60000u && prev_seq > 0) ? prev_rec[((prev_seq - 1) % 32u) * 2 + 1] : 0;
        sn.seq = prev_seq;
        for (int i = 0; i < 32 && (uint32_t)i < prev_seq; i++) {
            uint32_t idx = (prev_seq > 32u) ? (prev_seq - 32u + (uint32_t)i) : (uint32_t)i;
            sn.rec[i * 2] = prev_rec[idx * 2];
            sn.rec[i * 2 + 1] = prev_rec[idx * 2 + 1];
        }
        if (esp_partition_erase_range(s_diag_part, 0x4C0000, 0x1000) == ESP_OK) {
            esp_partition_write(s_diag_part, 0x4C0000, &sn, sizeof(sn));
        }
    }
    // 复位轨迹计数，开始记录本次启动
    s_diag_magic = 0xD1A60000u;
    s_diag_seq = 0;
    s_diag_boot_id++;
    nav_diag_mark(10, s_boot_reason);
    xTaskCreate(diag_flush_task, "diag_fl", 4096, nullptr, 2, nullptr);

    // Initialize NVS flash for WiFi configuration
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "Erasing NVS flash to fix corruption");
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Initialize and run the application
    auto& app = Application::GetInstance();
    nav_diag_mark(11, 0);
    app.Initialize();
    nav_diag_mark(12, 0);
    nav_panel_init();   // 导航覆盖层：8080 接收手机推送 + LVGL 导航页
    nav_diag_mark(13, 0);
    app.Run();  // This function runs the main event loop and never returns
}
