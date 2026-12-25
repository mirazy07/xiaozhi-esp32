#ifndef __CUSTOM_LCD_DISPLAY_H__
#define __CUSTOM_LCD_DISPLAY_H__

#include "lcd_display.h"

// // SPI LCD显示器
class CustomLcdDisplay : public LcdDisplay {
public:
    CustomLcdDisplay(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_handle_t panel,
                  int width, int height, int offset_x, int offset_y,
                  bool mirror_x, bool mirror_y, bool swap_xy);
    void SetupUI() override;
    void SetChatMessage(const char* role, const char* content) override;
    bool SetEmotion(const char* emotion) override;
    void SetStatus(const char* status) override;
    void ApplyStopwatchHomeStyle();
    const char* GetStatusText() const { return status_label_ ? lv_label_get_text(status_label_) : ""; }
private:
    static void grok_timer_cb(lv_timer_t* t);
    static bool lvgl_port_flush_io_ready_callback(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx);
    static void lvgl_port_flush_callback(lv_display_t *drv, const lv_area_t *area, uint8_t *color_map);
};



void custom_lcd_apply_stopwatch_home(void);

#endif // __CUSTOM_LCD_DISPLAY_H__