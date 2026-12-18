/* lv_conf.h — configuracion minima LVGL 9.6.1 para LilyGO T-HMI (320x240). */
#ifndef LV_CONF_H
#define LV_CONF_H

/* --- Color / display --- */
#define LV_COLOR_FORMAT_DEFAULT LV_COLOR_FORMAT_RGB565

/* --- Memoria: pool TLSF de 192 KB en PSRAM con fallback a interna --- */
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void *u360_lv_mem_pool_alloc(size_t size);
#ifdef __cplusplus
}
#endif
#define LV_MEM_POOL_ALLOC(size) u360_lv_mem_pool_alloc(size)
#define LV_MEM_SIZE (192ul * 1024ul)

/* --- Widgets (solo los usados por la UI) --- */
#define LV_USE_BUTTON 1
#define LV_USE_LABEL 1
#define LV_USE_CANVAS 1
#define LV_USE_WINDOW 1
#define LV_USE_BAR 0
#define LV_USE_SLIDER 0
#define LV_USE_BUTTONMATRIX 0
#define LV_USE_CHART 0
#define LV_USE_TABLE 0
#define LV_USE_DROPDOWN 0
#define LV_USE_KEYBOARD 0
#define LV_USE_LIST 0
#define LV_USE_MENU 0
#define LV_USE_MSGBOX 0
#define LV_USE_SPAN 0
#define LV_USE_SPINNER 0
#define LV_USE_SPINBOX 0
#define LV_USE_SCALE 0
#define LV_USE_ROLLER 0
#define LV_USE_TEXTAREA 0
#define LV_USE_CHECKBOX 0
#define LV_USE_SWITCH 0
#define LV_USE_LED 0
#define LV_USE_METER 0
#define LV_USE_ARC 0
#define LV_USE_ANIMIMG 0
#define LV_USE_CALENDAR 0
#define LV_USE_COLORWHEEL 0
#define LV_USE_IMGNBTN 0
#define LV_USE_IMAGEBUTTON 0
#define LV_USE_BARCODE 0
#define LV_USE_LINE 0

/* --- Fuentes para pantalla 320x240 --- */
#define LV_FONT_DEFAULT &lv_font_montserrat_12
#define LV_FONT_MONTSERRAT_10 1
#define LV_FONT_MONTSERRAT_12 1
#define LV_FONT_MONTSERRAT_14 1
#define LV_FONT_MONTSERRAT_16 1
#define LV_FONT_MONTSERRAT_18 0
#define LV_FONT_MONTSERRAT_20 0
#define LV_FONT_MONTSERRAT_24 0
#define LV_FONT_MONTSERRAT_28 0
#define LV_FONT_MONTSERRAT_32 0
#define LV_FONT_MONTSERRAT_48 0
#define LV_FONT_MONTSERRAT_14_ALIGNED 0

/* --- Log --- */
#define LV_USE_LOG 1
#define LV_LOG_LEVEL LV_LOG_LEVEL_WARN
#define LV_LOG_PRINTF 0

/* --- Miscelanea --- */
#define LV_USE_SNAPSHOT 0
#define LV_USE_MONKEY 0
#define LV_USE_GRIDNAV 0
#define LV_USE_VECTOR_GRAPHIC 0
#define LV_USE_FLOAT 1
#define LV_USE_PPA 0
#define LV_DRAW_SW_SUPPORT_RGB565_SWAPPED 0
#define LV_DRAW_SW_SUPPORT_ARGB8888 0
#define LV_DRAW_SW_SUPPORT_ARGB8888_PREMULTIPLIED 0
#define LV_DRAW_SW_SUPPORT_XRGB8888 0
#define LV_USE_FS_ARDUINO_SD 0
#define LV_USE_FS_ARDUINO_ESP_LITTLEFS 0
#define LV_DRAW_BUF_STRIDE_ALIGN 1
#define LV_DRAW_BUF_ALIGN 4

#endif /* LV_CONF_H */
