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
#include "nav_ble.h"

#define TAG "main"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include <string.h>

// 轻量 RAM 环形轨迹（不擦写 flash，避免与启动期 mmap/WiFi/BLE 争用 flash cache）
static volatile uint32_t s_ram_diag[64 * 3];
static volatile uint32_t s_ram_diag_pos = 0;

extern "C" void nav_diag_mark(int step, uint32_t arg) {
    uint32_t key = 0xA5000000u | ((uint32_t)step & 0xFFFFu);
    for (int k = 0; k < 64; ++k) {
        if (s_ram_diag[k * 3] == key) return; // 同一 stage 只保留首次记录，避免热路径回调冲掉开机轨迹
    }
    uint32_t i = s_ram_diag_pos % 64u;
    s_ram_diag[i * 3] = key;
    s_ram_diag[i * 3 + 1] = arg;
    s_ram_diag[i * 3 + 2] = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    s_ram_diag_pos = (i + 1u) % 64u;
}

extern "C" void nav_diag_get_ring(uint32_t* out_words) {
    uint32_t pos = s_ram_diag_pos % 64u;
    out_words[0] = pos;
    for (int k = 0; k < 64; ++k) {
        uint32_t idx = (pos + (uint32_t)k) % 64u;
        out_words[1 + k * 3 + 0] = s_ram_diag[idx * 3 + 0];
        out_words[1 + k * 3 + 1] = s_ram_diag[idx * 3 + 1];
        out_words[1 + k * 3 + 2] = s_ram_diag[idx * 3 + 2];
    }
}

static void* s_act_stack_mem = nullptr;
static StaticTask_t s_act_tcb;

extern "C" void* nav_get_act_stack_mem(void) { return s_act_stack_mem; }
extern "C" StaticTask_t* nav_get_act_tcb(void) { return &s_act_tcb; }
extern "C" void nav_free_act_stack_mem(void) {
    void* p = s_act_stack_mem;
    if (p != nullptr) {
        s_act_stack_mem = nullptr;
        heap_caps_free(p);
        nav_diag_mark(9, (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    }
}

extern "C" void app_main(void)
{
    // Reserve activation stack before WiFi/BT/SD fragment internal RAM; freed back after activation done.
    s_act_stack_mem = heap_caps_malloc(8192, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    nav_diag_mark(8, (uint32_t)s_act_stack_mem);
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


    // Initialize and run the application
    auto& app = Application::GetInstance();
    nav_diag_mark(11, 0);
    app.Initialize();
    nav_diag_mark(12, 0);
    // BLE 在 WiFi/Assets/音频初始化完成后启动，避免与启动期 flash mmap/cache 操作冲突
    nav_diag_mark(22, 0);
    nav_ble_init();
    nav_diag_mark(23, 0);
    nav_panel_init();   // 导航覆盖层：8080 接收手机推送 + LVGL 导航页
    { extern volatile int g_app_main_after_init; g_app_main_after_init = 1; }
    nav_diag_mark(13, 0);
    nav_diag_mark(16, 0);
    app.Run();  // This function runs the main event loop and never returns
}
