#pragma once
#include <stdint.h>
#include <lvgl.h>

typedef struct NavBmp { const lv_img_dsc_t* dsc; uint16_t w; uint16_t h; } NavBmp;
typedef struct NavGlyph { uint16_t cp; uint32_t off; uint8_t w; uint8_t h; int8_t oy; uint8_t adv; } NavGlyph;

extern const NavBmp NAV_BMP_ARROW[5];
extern const NavBmp NAV_BMP_ARROW_SM[5];   // 0 right, 1 left, 2 straight, 3 uturn, 4 arrive
extern const NavBmp NAV_BMP_MAP;
extern const NavBmp NAV_BMP_GPS;
extern const NavBmp NAV_BMP_TIP;
extern const NavBmp NAV_BMP_HINT;
extern const NavBmp NAV_BMP_PHRASE[5];
extern const NavBmp NAV_BMP_CARD_T[4];
extern const NavBmp NAV_BMP_DIGIT[10];
extern const uint8_t NAV_GLYPH_DATA[];
extern const NavGlyph NAV_GLYPHS[];
extern const int NAV_GLYPH_COUNT;
