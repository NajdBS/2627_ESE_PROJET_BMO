#include "bmo_screen.h"
#include "bmo_bitmaps.h"
#include "bsp.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define BMO_SPLASH_DANCE_ENABLE 1
#define BMO_RADAR_RULER_STYLE   1
#define BMO_IDLE_PIE_DELAY_MS   20000u

/* Idle pie animation sub-phase durations after the initial 20 s wait */
#define BMO_IDLE_ANGRY_MS       2300u
#define BMO_IDLE_THROW_MS       1200u
#define BMO_IDLE_SPLAT_MS       2600u
#define BMO_IDLE_WIPE_MS        1600u

typedef enum {
    PWR_HDR_BAT = 0,
    PWR_HDR_USB_TEXT,
    PWR_HDR_USB_ICON,
    PWR_HDR_USB_BAT
} pwr_hdr_mode_t;

/* Current active emotion displayed on the robot */
static bmo_face_t current_face = BMO_FACE_NORMAL;

/* Auto-blink & 20s idle impatience state for the default face */
static uint32_t last_blink_time = 0;
static uint8_t  is_blinking = 0;
static uint32_t idle_enter_ms = 0;
static bool     idle_timer_armed = false;
static bool     idle_pie_throw_triggered = false;
static bool     idle_pie_throw_latched = false;
static bool     idle_is_angry_active = false;

/* Eye tracking sweep parameters for search mode */
static int8_t   look_offset = 0;
static int8_t   look_dir = 1;
static uint32_t last_look_time = 0;

/* Cached telemetry and can breakdown values */
static float   telem_vbat = 3.92f;
static uint8_t telem_cans = 0;
static uint8_t telem_cans_red = 0;
static uint8_t telem_cans_green = 0;
static uint8_t telem_cans_blue = 0;
static char    telem_state[16] = "IDLE";

/* Cached power state for header icons & PWR screens */
static uint8_t  pwr_soc_pct = 0;
static bool     pwr_usb_connected = false;
static bool     pwr_has_battery = false;
static uint8_t  pwr_charge_status = 0;
static uint16_t pwr_charge_ma = 0;

/* Cached 2D LiDAR radar map state */
static const uint16_t *radar_distances = NULL;
static uint16_t radar_max_range_mm = 1000;
static bool     radar_can_locked = false;
static uint16_t radar_obj_dist_mm = 0;
static int16_t  radar_obj_angle_deg = 0;
static uint16_t radar_obj_width_mm = 0;

/* Bottom status lines & optional progress bar */
static char    status_line[26] = "";
static char    status_line2[26] = "";
static uint8_t status_progress = BMO_SCREEN_PROGRESS_HIDDEN;

/* Software vertical clipping window (used to isolate Blue zone & Phase 4 wipe) */
static int clip_min_y = 0;
static int clip_max_y = 63;

static void px_clip(int x, int y, SSD1306_COLOR c) {
    if (x >= 0 && x <= 127 && y >= clip_min_y && y <= clip_max_y) {
        ssd1306_DrawPixel((uint8_t)x, (uint8_t)y, c);
    }
}

static void line_clip(int x1, int y1, int x2, int y2, SSD1306_COLOR c) {
    int dx = (x2 >= x1) ? (x2 - x1) : (x1 - x2);
    int dy = (y2 >= y1) ? (y2 - y1) : (y1 - y2);
    int sx = (x1 < x2) ? 1 : -1;
    int sy = (y1 < y2) ? 1 : -1;
    int err = dx - dy;

    for (;;) {
        px_clip(x1, y1, c);
        if (x1 == x2 && y1 == y2) {
            break;
        }
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x1 += sx; }
        if (e2 <  dx) { err += dx; y1 += sy; }
    }
}

static void fill_rect_clip(int x1, int y1, int x2, int y2, SSD1306_COLOR c) {
    int xs = (x1 < x2) ? x1 : x2;
    int xe = (x1 < x2) ? x2 : x1;
    int ys = (y1 < y2) ? y1 : y2;
    int ye = (y1 < y2) ? y2 : y1;
    for (int y = ys; y <= ye; y++) {
        for (int x = xs; x <= xe; x++) {
            px_clip(x, y, c);
        }
    }
}

static void fill_circle_clip(int xc, int yc, int r, SSD1306_COLOR c) {
    if (r <= 0) {
        px_clip(xc, yc, c);
        return;
    }
    int x = -r;
    int y = 0;
    int err = 2 - 2 * r;
    do {
        line_clip(xc - x, yc + y, xc + x, yc + y, c);
        line_clip(xc - x, yc - y, xc + x, yc - y, c);
        int e = err;
        if (e <= y) { err += (++y) * 2 + 1; }
        if (e > x || err > y) { err += (++x) * 2 + 1; }
    } while (x < 0);
}

static void draw_thick_limb(int x0, int y0, int x1, int y1) {
    line_clip(x0, y0, x1, y1, White);
    line_clip(x0, y0 + 1, x1, y1 + 1, White);
}

/* =========================================================================
 * PUBLIC API SETTERS
 * ========================================================================= */
void BMO_Screen_Init(void) {
    current_face = BMO_FACE_NORMAL;
    last_blink_time = 0;
    is_blinking = 0;
    look_offset = 0;
    idle_enter_ms = 0;
    idle_timer_armed = false;
    idle_pie_throw_triggered = false;
    idle_pie_throw_latched = false;
    idle_is_angry_active = false;
    status_line[0] = '\0';
    status_line2[0] = '\0';
    status_progress = BMO_SCREEN_PROGRESS_HIDDEN;
}

void BMO_Screen_SetFace(bmo_face_t face) {
    if (current_face != face) {
        current_face = face;
        is_blinking = 0;
        look_offset = 0;
        if (face == BMO_FACE_NORMAL) {
            idle_timer_armed = false;
        }
        idle_pie_throw_triggered = false;
        idle_pie_throw_latched = false;
        idle_is_angry_active = false;
    }
}

bmo_face_t BMO_Screen_GetFace(void) {
    return current_face;
}

void BMO_Screen_ResetIdleTimer(uint32_t now_ms) {
    idle_enter_ms = now_ms;
    idle_timer_armed = true;
    idle_pie_throw_triggered = false;
    idle_pie_throw_latched = false;
    idle_is_angry_active = false;
}

bool BMO_Screen_ConsumePieThrowTrigger(void) {
    bool triggered = idle_pie_throw_triggered;
    idle_pie_throw_triggered = false;
    return triggered;
}

bool BMO_Screen_IsIdleAngry(void) {
    return idle_is_angry_active;
}

void BMO_Screen_SetTelemetry(float vbat, uint8_t cans, const char *state_str) {
    telem_vbat = vbat;
    telem_cans = cans;
    if (state_str != NULL) {
        snprintf(telem_state, sizeof(telem_state), "%s", state_str);
    }
}

void BMO_Screen_SetCanStats(uint8_t red, uint8_t green, uint8_t blue) {
    telem_cans_red   = red;
    telem_cans_green = green;
    telem_cans_blue  = blue;
}

void BMO_Screen_SetPowerInfo(uint8_t soc_pct,
                             bool usb_connected,
                             bool has_battery,
                             uint8_t charge_status,
                             uint16_t charge_ma) {
    pwr_soc_pct       = (soc_pct > 100u) ? 100u : soc_pct;
    pwr_usb_connected = usb_connected;
    pwr_has_battery   = has_battery;
    pwr_charge_status = charge_status;
    pwr_charge_ma     = charge_ma;
}

void BMO_Screen_SetRadarMap(const uint16_t *distances_360,
                            uint16_t max_range_mm,
                            bool can_locked,
                            uint16_t obj_dist_mm,
                            int16_t obj_angle_deg,
                            uint16_t obj_width_mm,
                            uint16_t tof_mm) {
    (void)tof_mm;
    radar_distances     = distances_360;
    radar_max_range_mm  = (max_range_mm > 100u) ? max_range_mm : 1000u;
    radar_can_locked    = can_locked;
    radar_obj_dist_mm   = obj_dist_mm;
    radar_obj_angle_deg = obj_angle_deg;
    radar_obj_width_mm  = obj_width_mm;
}

void BMO_Screen_SetStatusLine(const char *text) {
    snprintf(status_line, sizeof(status_line), "%s", (text != NULL) ? text : "");
}

void BMO_Screen_SetStatusLine2(const char *text) {
    snprintf(status_line2, sizeof(status_line2), "%s", (text != NULL) ? text : "");
}

void BMO_Screen_SetProgress(uint8_t percent) {
    status_progress = (percent > 100u && percent != BMO_SCREEN_PROGRESS_HIDDEN) ? 100u : percent;
}

/* =========================================================================
 * COMPACT 4x6 FONT (used for 2-line SEARCH HUD) & 3x5 RADAR RULER DIGITS
 * ========================================================================= */
typedef struct {
    uint8_t w;
    uint8_t r[6];
} glyph_4x6_t;

static void get_glyph_4x6(char ch, glyph_4x6_t *out) {
    static const glyph_4x6_t digits[10] = {
        {4, {0x6, 0x9, 0x9, 0x9, 0x9, 0x6}}, /* 0 */
        {4, {0x2, 0x6, 0x2, 0x2, 0x2, 0x7}}, /* 1 */
        {4, {0x6, 0x9, 0x2, 0x4, 0x8, 0xF}}, /* 2 */
        {4, {0xE, 0x1, 0x6, 0x1, 0x1, 0xE}}, /* 3 */
        {4, {0x9, 0x9, 0xF, 0x1, 0x1, 0x1}}, /* 4 */
        {4, {0xF, 0x8, 0xE, 0x1, 0x1, 0xE}}, /* 5 */
        {4, {0x7, 0x8, 0xE, 0x9, 0x9, 0x6}}, /* 6 */
        {4, {0xF, 0x1, 0x2, 0x4, 0x4, 0x4}}, /* 7 */
        {4, {0x6, 0x9, 0x6, 0x9, 0x9, 0x6}}, /* 8 */
        {4, {0x6, 0x9, 0x7, 0x1, 0x1, 0xE}}  /* 9 */
    };
    if (ch >= '0' && ch <= '9') {
        *out = digits[ch - '0'];
        return;
    }
    /* Keep dedicated lowercase glyphs (c, d, m, x); map any other a..z to uppercase */
    if (ch >= 'a' && ch <= 'z' && ch != 'c' && ch != 'd' && ch != 'm' && ch != 'x') {
        ch = (char)(ch - 'a' + 'A');
    }
    switch (ch) {
        case 'A': *out = (glyph_4x6_t){4, {0x6, 0x9, 0x9, 0xF, 0x9, 0x9}}; break;
        case 'B': *out = (glyph_4x6_t){4, {0xE, 0x9, 0xE, 0x9, 0x9, 0xE}}; break;
        case 'C': *out = (glyph_4x6_t){4, {0x6, 0x9, 0x8, 0x8, 0x9, 0x6}}; break;
        case 'D': *out = (glyph_4x6_t){4, {0xE, 0x9, 0x9, 0x9, 0x9, 0xE}}; break;
        case 'E': *out = (glyph_4x6_t){4, {0xF, 0x8, 0xE, 0x8, 0x8, 0xF}}; break;
        case 'F': *out = (glyph_4x6_t){4, {0xF, 0x8, 0xE, 0x8, 0x8, 0x8}}; break;
        case 'G': *out = (glyph_4x6_t){4, {0x7, 0x8, 0xB, 0x9, 0x9, 0x7}}; break;
        case 'H': *out = (glyph_4x6_t){4, {0x9, 0x9, 0xF, 0x9, 0x9, 0x9}}; break;
        case 'I': *out = (glyph_4x6_t){3, {0x7, 0x2, 0x2, 0x2, 0x2, 0x7}}; break;
        case 'J': *out = (glyph_4x6_t){4, {0x7, 0x1, 0x1, 0x9, 0x9, 0x6}}; break;
        case 'K': *out = (glyph_4x6_t){4, {0x9, 0xA, 0xC, 0xA, 0x9, 0x9}}; break;
        case 'L': *out = (glyph_4x6_t){4, {0x8, 0x8, 0x8, 0x8, 0x8, 0xF}}; break;
        case 'M': *out = (glyph_4x6_t){5, {0x11, 0x1B, 0x15, 0x11, 0x11, 0x11}}; break;
        case 'N': *out = (glyph_4x6_t){4, {0x9, 0xD, 0xF, 0xB, 0x9, 0x9}}; break;
        case 'O': *out = (glyph_4x6_t){4, {0x6, 0x9, 0x9, 0x9, 0x9, 0x6}}; break;
        case 'P': *out = (glyph_4x6_t){4, {0xE, 0x9, 0x9, 0xE, 0x8, 0x8}}; break;
        case 'Q': *out = (glyph_4x6_t){4, {0x6, 0x9, 0x9, 0xB, 0xA, 0x5}}; break;
        case 'R': *out = (glyph_4x6_t){4, {0xE, 0x9, 0x9, 0xE, 0xA, 0x9}}; break;
        case 'S': *out = (glyph_4x6_t){4, {0x7, 0x8, 0x6, 0x1, 0x1, 0xE}}; break;
        case 'T': *out = (glyph_4x6_t){3, {0x7, 0x2, 0x2, 0x2, 0x2, 0x2}}; break;
        case 'U': *out = (glyph_4x6_t){4, {0x9, 0x9, 0x9, 0x9, 0x9, 0x6}}; break;
        case 'V': *out = (glyph_4x6_t){4, {0x9, 0x9, 0x9, 0x9, 0x6, 0x6}}; break;
        case 'W': *out = (glyph_4x6_t){5, {0x11, 0x11, 0x11, 0x15, 0x1B, 0x11}}; break;
        case 'X': *out = (glyph_4x6_t){4, {0x9, 0x9, 0x6, 0x6, 0x9, 0x9}}; break;
        case 'Y': *out = (glyph_4x6_t){4, {0x9, 0x9, 0x6, 0x2, 0x2, 0x2}}; break;
        case 'Z': *out = (glyph_4x6_t){4, {0xF, 0x1, 0x2, 0x4, 0x8, 0xF}}; break;
        case 'c': *out = (glyph_4x6_t){4, {0x0, 0x7, 0x8, 0x8, 0x8, 0x7}}; break;
        case 'd': *out = (glyph_4x6_t){4, {0x1, 0x1, 0x7, 0x9, 0x9, 0x7}}; break;
        case 'm': *out = (glyph_4x6_t){5, {0x00, 0x1A, 0x15, 0x15, 0x15, 0x15}}; break;
        case 'x': *out = (glyph_4x6_t){4, {0x0, 0x9, 0x6, 0x6, 0x9, 0x0}}; break;
        case '@': *out = (glyph_4x6_t){5, {0x0E, 0x11, 0x17, 0x15, 0x10, 0x0E}}; break;
        case '(': *out = (glyph_4x6_t){2, {0x1, 0x2, 0x2, 0x2, 0x2, 0x1}}; break;
        case ')': *out = (glyph_4x6_t){2, {0x2, 0x1, 0x1, 0x1, 0x1, 0x2}}; break;
        case '+': *out = (glyph_4x6_t){3, {0x0, 0x0, 0x2, 0x7, 0x2, 0x0}}; break;
        case '-': *out = (glyph_4x6_t){3, {0x0, 0x0, 0x0, 0x7, 0x0, 0x0}}; break;
        case ',': *out = (glyph_4x6_t){2, {0x0, 0x0, 0x0, 0x0, 0x1, 0x2}}; break;
        case '>': *out = (glyph_4x6_t){3, {0x0, 0x4, 0x2, 0x1, 0x2, 0x4}}; break;
        case ':': *out = (glyph_4x6_t){1, {0x0, 0x1, 0x0, 0x1, 0x0, 0x0}}; break;
        case '.': *out = (glyph_4x6_t){1, {0x0, 0x0, 0x0, 0x0, 0x0, 0x1}}; break;
        case '!': *out = (glyph_4x6_t){1, {0x1, 0x1, 0x1, 0x1, 0x0, 0x1}}; break;
        case '/': *out = (glyph_4x6_t){3, {0x1, 0x1, 0x2, 0x2, 0x4, 0x4}}; break;
        default:  *out = (glyph_4x6_t){2, {0x0, 0x0, 0x0, 0x0, 0x0, 0x0}}; break;
    }
}

static int measure_small_4x6(const char *str) {
    int w = 0;
    glyph_4x6_t g;
    for (int i = 0; str[i] != '\0'; i++) {
        get_glyph_4x6(str[i], &g);
        w += g.w + (str[i + 1] != '\0' ? 1 : 0);
    }
    return w;
}

static void draw_small_4x6_centered(int y, const char *str) {
    int cur_x = (128 - measure_small_4x6(str)) / 2;
    glyph_4x6_t g;
    for (int i = 0; str[i] != '\0'; i++) {
        get_glyph_4x6(str[i], &g);
        for (int r = 0; r < 6; r++) {
            uint8_t bits = g.r[r];
            for (int c = 0; c < g.w; c++) {
                if (bits & (1u << (g.w - 1 - c))) {
                    px_clip(cur_x + c, y + r, White);
                }
            }
        }
        cur_x += g.w + 1;
    }
}

/* =========================================================================
 * YELLOW TOP HEADER BAR (y = 0..10) & V2 POWER ICONS
 * ========================================================================= */
static void draw_battery_inverted(uint8_t x, uint8_t y, uint8_t pct) {
    ssd1306_DrawRectangle(x, y, (uint8_t)(x + 13), (uint8_t)(y + 6), Black);
    ssd1306_FillRectangle((uint8_t)(x + 14), (uint8_t)(y + 2),
                          (uint8_t)(x + 15), (uint8_t)(y + 4), Black);
    uint8_t bars = (uint8_t)((pct + 5u) / 10u);
    if (bars > 10u) bars = 10u;
    if (bars > 0u) {
        ssd1306_FillRectangle((uint8_t)(x + 2), (uint8_t)(y + 2),
                              (uint8_t)(x + 1 + bars), (uint8_t)(y + 4), Black);
    }
}

static void draw_usb_plug_inverted(uint8_t x, uint8_t y) {
    ssd1306_DrawRectangle(x, (uint8_t)(y + 1), (uint8_t)(x + 3), (uint8_t)(y + 5), Black);
    ssd1306_DrawPixel((uint8_t)(x + 1), (uint8_t)(y + 3), Black);
    ssd1306_FillRectangle((uint8_t)(x + 4), y, (uint8_t)(x + 8), (uint8_t)(y + 6), Black);
    ssd1306_Line((uint8_t)(x + 9), (uint8_t)(y + 3), (uint8_t)(x + 10), (uint8_t)(y + 3), Black);
}

static pwr_hdr_mode_t get_auto_pwr_hdr_mode(void) {
    if (pwr_usb_connected && pwr_has_battery) {
        return PWR_HDR_USB_BAT;
    }
    if (pwr_usb_connected && !pwr_has_battery) {
        return PWR_HDR_USB_TEXT;
    }
    return PWR_HDR_BAT;
}

static void draw_v2_header_bar(const char *left_text,
                               bool show_cans,
                               pwr_hdr_mode_t rmode,
                               const char *mid_text) {
    char buf[16];
    ssd1306_FillRectangle(0, 0, 127, 10, White);
    ssd1306_SetCursor(2, 2);
    ssd1306_WriteString((char *)left_text, Font_6x8, Black);

    if (mid_text != NULL) {
        ssd1306_SetCursor(42, 2);
        ssd1306_WriteString((char *)mid_text, Font_6x8, Black);
    } else if (show_cans) {
        uint8_t can_x = (rmode == PWR_HDR_USB_BAT) ? 51u :
                        ((rmode == PWR_HDR_USB_ICON) ? 56u : 72u);
        snprintf(buf, sizeof(buf), "CAN:%u", (unsigned)telem_cans);
        ssd1306_SetCursor(can_x, 2);
        ssd1306_WriteString(buf, Font_6x8, Black);
    }

    switch (rmode) {
        case PWR_HDR_BAT:
            draw_battery_inverted(109, 2, pwr_soc_pct);
            break;
        case PWR_HDR_USB_TEXT:
            ssd1306_SetCursor(107, 2);
            ssd1306_WriteString("USB", Font_6x8, Black);
            break;
        case PWR_HDR_USB_ICON:
            draw_usb_plug_inverted(94, 2);
            ssd1306_SetCursor(108, 2);
            ssd1306_WriteString("USB", Font_6x8, Black);
            break;
        case PWR_HDR_USB_BAT:
            draw_usb_plug_inverted(88, 2);
            ssd1306_Line(101, 5, 105, 5, Black);
            ssd1306_Line(103, 3, 103, 7, Black);
            draw_battery_inverted(109, 2, pwr_soc_pct);
            break;
    }
}

/* Compact 10 px header preserved for full-size V1 2D LiDAR Radar */
static void draw_radar_header_bar(const char *left_text) {
    char buf[12];
    ssd1306_FillRectangle(0, 0, 127, 9, White);
    ssd1306_SetCursor(2, 1);
    ssd1306_WriteString((char *)left_text, Font_6x8, Black);
    snprintf(buf, sizeof(buf), "CAN:%u", (unsigned)telem_cans);
    ssd1306_SetCursor((uint8_t)(126 - 6 * strlen(buf)), 1);
    ssd1306_WriteString(buf, Font_6x8, Black);
}

static void draw_footer_bar(const char *line, uint8_t progress) {
    size_t len = (line != NULL) ? strlen(line) : 0u;
    if (progress != BMO_SCREEN_PROGRESS_HIDDEN) {
        ssd1306_DrawRectangle(1, 55, 50, 62, White);
        uint8_t w = (uint8_t)((46u * progress) / 100u);
        if (w > 0u) {
            ssd1306_FillRectangle(3, 57, (uint8_t)(3 + w - 1), 60, White);
        }
        if (len > 12u) len = 12u;
        char txt[13];
        if (len > 0u) memcpy(txt, line, len);
        txt[len] = '\0';
        ssd1306_SetCursor(55, 55);
        ssd1306_WriteString(txt, Font_6x8, White);
    } else if (len > 0u) {
        int x = (128 - 6 * (int)len) / 2;
        if (x < 0) x = 0;
        ssd1306_SetCursor((uint8_t)x, 55);
        ssd1306_WriteString((char *)line, Font_6x8, White);
    }
}

/* =========================================================================
 * 2D LIDAR RADAR MAP (V1 LARGE PLOT + 3x5 GRADUATED BOTTOM RULER)
 * ========================================================================= */
#if (BMO_RADAR_RULER_STYLE != 0)
static const uint8_t micro_digits_3x5[10][5] = {
    {0x7, 0x5, 0x5, 0x5, 0x7}, /* 0 */
    {0x2, 0x6, 0x2, 0x2, 0x7}, /* 1 */
    {0x7, 0x1, 0x7, 0x4, 0x7}, /* 2 */
    {0x7, 0x1, 0x7, 0x1, 0x7}, /* 3 */
    {0x5, 0x5, 0x7, 0x1, 0x1}, /* 4 */
    {0x7, 0x4, 0x7, 0x1, 0x7}, /* 5 */
    {0x7, 0x4, 0x7, 0x5, 0x7}, /* 6 */
    {0x7, 0x1, 0x1, 0x2, 0x2}, /* 7 */
    {0x7, 0x5, 0x7, 0x5, 0x7}, /* 8 */
    {0x7, 0x5, 0x7, 0x1, 0x7}  /* 9 */
};

static void draw_micro_digit(int x, int y, uint8_t d) {
    if (d > 9u) return;
    for (int r = 0; r < 5; r++) {
        uint8_t row = micro_digits_3x5[d][r];
        for (int c = 0; c < 3; c++) {
            if ((row & (1u << (2 - c))) && (x + c >= 0) && (x + c < 128)) {
                ssd1306_DrawPixel((uint8_t)(x + c), (uint8_t)(y + r), White);
            }
        }
    }
}

static void draw_micro_m(int x, int y) {
    static const uint8_t glyph_m[4] = {0x1A, 0x15, 0x15, 0x15};
    for (int r = 0; r < 4; r++) {
        uint8_t row = glyph_m[r];
        for (int c = 0; c < 5; c++) {
            if ((row & (1u << (4 - c))) && (x + c >= 0) && (x + c < 128)) {
                ssd1306_DrawPixel((uint8_t)(x + c), (uint8_t)(y + 1 + r), White);
            }
        }
    }
}

static void draw_micro_ruler_label_centered(int cx, int y, unsigned int cm) {
    if (cm > 0u && (cm % 100u) == 0u && (cm / 100u) <= 9u) {
        int x = cx - 4;
        draw_micro_digit(x, y, (uint8_t)(cm / 100u));
        draw_micro_m(x + 4, y);
        return;
    }
    char s[6];
    int n = snprintf(s, sizeof(s), "%u", cm);
    if (n <= 0) return;
    int total_w = n * 4 - 1;
    int x = cx - total_w / 2;
    for (int i = 0; i < n; i++) {
        draw_micro_digit(x + i * 4, y, (uint8_t)(s[i] - '0'));
    }
}
#endif

static void draw_lidar_radar_map(void) {
    char hdr[24];
    if (radar_can_locked && radar_obj_dist_mm > 0u) {
        unsigned int dist_cm = (unsigned int)((radar_obj_dist_mm + 5u) / 10u);
        snprintf(hdr, sizeof(hdr), "CAN %umm@%ucm", radar_obj_width_mm, dist_cm);
    } else if (radar_obj_dist_mm > 0u) {
        snprintf(hdr, sizeof(hdr), "WALL DETECTED");
    } else {
        snprintf(hdr, sizeof(hdr), "SEARCHING...");
    }
    draw_radar_header_bar(hdr);

    const int mcx = 64;
#if (BMO_RADAR_RULER_STYLE != 0)
    const int mcy = 35;
    const int max_plot_y = 53;
#else
    const int mcy = 37;
    const int max_plot_y = 63;
#endif
    const int mrad_y = 25;
    const float px_per_mm = (float)mrad_y / (float)radar_max_range_mm;
    const float deg_to_rad = 0.01745329f;
    const uint16_t step_mm = (radar_max_range_mm <= 600u) ? 200u : 500u;

    /* Directional chevron for BMO pointing forward (up = 0 deg) */
    ssd1306_Line(mcx, (uint8_t)(mcy - 3), mcx - 2, (uint8_t)(mcy + 2), White);
    ssd1306_Line(mcx, (uint8_t)(mcy - 3), mcx + 2, (uint8_t)(mcy + 2), White);
    ssd1306_Line(mcx - 1, (uint8_t)(mcy + 1), mcx + 1, (uint8_t)(mcy + 1), White);

    if (radar_distances != NULL) {
        for (int deg = 0; deg < 360; deg++) {
            uint16_t d = radar_distances[deg];
            if (d >= BSP_LIDAR_MIN_DIST_MM) {
                float rad = (float)deg * deg_to_rad;
                int px = (int)((float)mcx + sinf(rad) * (float)d * px_per_mm + 1000.5f) - 1000;
                int py = (int)((float)mcy - cosf(rad) * (float)d * px_per_mm + 1000.5f) - 1000;
                if (px >= 1 && px <= 126 && py >= 11 && py <= max_plot_y) {
                    ssd1306_DrawPixel((uint8_t)px, (uint8_t)py, White);
                }
            }
        }
    }

    if (radar_can_locked && radar_obj_dist_mm > 0u) {
        float rad = (float)radar_obj_angle_deg * deg_to_rad;
        int tx = (int)((float)mcx + sinf(rad) * (float)radar_obj_dist_mm * px_per_mm + 1000.5f) - 1000;
        int ty = (int)((float)mcy - cosf(rad) * (float)radar_obj_dist_mm * px_per_mm + 1000.5f) - 1000;
        if (tx < 4) tx = 4;
        if (tx > 123) tx = 123;
        if (ty < 14) ty = 14;
        if (ty > max_plot_y - 3) ty = max_plot_y - 3;
        ssd1306_DrawCircle((uint8_t)tx, (uint8_t)ty, 3, White);
    }

#if (BMO_RADAR_RULER_STYLE != 0)
    ssd1306_FillRectangle(0, 54, 127, 63, Black);
    ssd1306_Line(2, 56, 125, 56, White);
    ssd1306_Line(mcx, 54, mcx, 57, White);
    draw_micro_ruler_label_centered(mcx, 59, 0u);

    const uint16_t half_step_mm = step_mm / 2u;
    for (int k = 1; k <= 12; k++) {
        int offset_px = (int)((float)(half_step_mm * (uint16_t)k) * px_per_mm + 0.5f);
        int xl = mcx - offset_px;
        int xr = mcx + offset_px;
        bool is_major = ((k & 1) == 0);
        uint8_t tick_top = is_major ? 54u : 55u;
        unsigned int cm = (unsigned int)((step_mm * (unsigned int)(k / 2)) / 10u);

        if (xl >= 3) {
            ssd1306_Line((uint8_t)xl, tick_top, (uint8_t)xl, 57, White);
            if (is_major && xl >= 10) {
                draw_micro_ruler_label_centered(xl, 59, cm);
            }
        }
        if (xr <= 124) {
            ssd1306_Line((uint8_t)xr, tick_top, (uint8_t)xr, 57, White);
            if (is_major && xr <= 118) {
                draw_micro_ruler_label_centered(xr, 59, cm);
            }
        }
    }
#endif
}

/* =========================================================================
 * V2 PROCEDURAL FACES & BOOT / IDLE PIE ANIMATIONS
 * ========================================================================= */
static void draw_v2_eye(int x, int y, int r) {
    fill_circle_clip(x, y, r, White);
    px_clip(x - 2, y - 2, Black);
    px_clip(x - 1, y - 2, Black);
    px_clip(x - 2, y - 1, Black);
}

static void draw_mouth_smile(int cx, int cy) {
    line_clip(cx - 7, cy + 12, cx + 7, cy + 12, White);
    px_clip(cx - 8, cy + 11, White);
    px_clip(cx + 8, cy + 11, White);
    px_clip(cx - 9, cy + 10, White);
    px_clip(cx + 9, cy + 10, White);
}

static void draw_angry_face_v2(int cx, int shake_x, bool yelling, uint32_t now_ms) {
    int lx = 45 + shake_x;
    int rx = 83 + shake_x;
    int ey = 29;
    draw_v2_eye(lx, ey, 5);
    draw_v2_eye(rx, ey, 5);

    /* Slanted glare wedge cut on top of eyes */
    for (int d = -6; d <= 6; d++) {
        int cut_l = (int)lroundf(25.5f + ((float)d / 12.0f) * 5.0f);
        for (int y = 22; y <= cut_l; y++) px_clip(lx + d, y, Black);
        int cut_r = (int)lroundf(25.5f - ((float)d / 12.0f) * 5.0f);
        for (int y = 22; y <= cut_r; y++) px_clip(rx + d, y, Black);
    }

    draw_thick_limb(37 + shake_x, 20, 52 + shake_x, 26);
    draw_thick_limb(91 + shake_x, 20, 76 + shake_x, 26);

    /* Pulsing anime anger vein mark */
    if (((now_ms / 180u) % 2u) == 0u) {
        int vx = 101 + shake_x;
        int vy = 21;
        line_clip(vx - 3, vy - 1, vx - 1, vy - 1, White);
        line_clip(vx - 1, vy - 3, vx - 1, vy - 1, White);
        line_clip(vx + 1, vy - 3, vx + 1, vy - 1, White);
        line_clip(vx + 1, vy - 1, vx + 3, vy - 1, White);
        line_clip(vx - 3, vy + 1, vx - 1, vy + 1, White);
        line_clip(vx - 1, vy + 1, vx - 1, vy + 3, White);
        line_clip(vx + 1, vy + 1, vx + 3, vy + 1, White);
        line_clip(vx + 1, vy + 1, vx + 1, vy + 3, White);
    }

    if (yelling) {
        fill_circle_clip(cx + shake_x, 42, 4, White);
        fill_circle_clip(cx + shake_x, 42, 2, Black);
    } else {
        line_clip(cx - 7 + shake_x, 42, cx + 7 + shake_x, 42, White);
        px_clip(cx - 8 + shake_x, 43, White);
        px_clip(cx + 8 + shake_x, 43, White);
        px_clip(cx - 9 + shake_x, 44, White);
        px_clip(cx + 9 + shake_x, 44, White);
    }
}

static void draw_flying_pie(int px, int py, float scale) {
    clip_min_y = 16;
    clip_max_y = 63;

    int r_mid = (int)lroundf(4.5f * scale);
    if (r_mid < 2) r_mid = 2;
    int r_side = (int)lroundf(3.5f * scale);
    if (r_side < 1) r_side = 1;
    int rim_y = py + (int)lroundf(2.5f * scale);
    int half_span = (int)lroundf(7.0f * scale);
    if (half_span < 3) half_span = 3;

    /* Motion trails */
    line_clip(px - (int)lroundf(13.0f * scale), py + (int)lroundf(8.0f * scale),
              px - (int)lroundf(8.0f * scale),  py + (int)lroundf(5.0f * scale), White);
    line_clip(px - (int)lroundf(11.0f * scale), py + (int)lroundf(11.0f * scale),
              px - (int)lroundf(6.0f * scale),  py + (int)lroundf(8.0f * scale), White);

    /* Whipped cream dome + cherry */
    int side_dx = (int)lroundf(4.0f * scale);
    int top_dy  = (int)lroundf(2.0f * scale);
    int ch_dy   = (int)lroundf(6.2f * scale);
    int ch_r    = (int)lroundf(1.3f * scale);
    if (ch_r < 1) ch_r = 1;

    fill_circle_clip(px - side_dx, py, r_side, White);
    fill_circle_clip(px + side_dx, py, r_side, White);
    fill_circle_clip(px, py - top_dy, r_mid, White);
    fill_circle_clip(px, py - ch_dy, ch_r, White);

    if (scale >= 0.9f) {
        px_clip(px - (int)lroundf(2.0f * scale), py - (int)lroundf(scale), Black);
        px_clip(px + (int)lroundf(2.0f * scale), py, Black);
    }

    /* Dark rim separator + pie tin trapezoid */
    line_clip(px - half_span, rim_y, px + half_span, rim_y, Black);
    int tin_h = (int)lroundf(4.0f * scale);
    if (tin_h < 2) tin_h = 2;
    for (int dy = 0; dy <= tin_h; dy++) {
        int hw = (int)lroundf((7.2f - (float)dy * 0.55f) * scale);
        if (hw < 2) hw = 2;
        line_clip(px - hw, rim_y + 1 + dy, px + hw, rim_y + 1 + dy, White);
    }

    clip_min_y = 0;
    clip_max_y = 63;
}

static void draw_pie_splat(int drip_px) {
    clip_min_y = 16;
    clip_max_y = 53;

    fill_circle_clip(64, 34, 13, White);
    fill_circle_clip(50, 33,  8, White);
    fill_circle_clip(78, 34,  9, White);
    fill_circle_clip(56, 26,  6, White);
    fill_circle_clip(73, 26,  6, White);
    fill_circle_clip(55, 41,  6, White);
    fill_circle_clip(74, 40,  6, White);
    fill_circle_clip(33, 24,  2, White);
    fill_circle_clip(95, 25,  2, White);
    fill_circle_clip(36, 43,  1, White);
    fill_circle_clip(93, 44,  2, White);

    if (drip_px > 0) {
        int d1 = 43 + drip_px; if (d1 > 53) d1 = 53;
        int d2 = 45 + drip_px; if (d2 > 53) d2 = 53;
        int d3 = 43 + ((drip_px > 1) ? (drip_px - 1) : 1); if (d3 > 53) d3 = 53;
        fill_rect_clip(49, 43, 51, d1, White);
        fill_rect_clip(63, 45, 65, d2, White);
        fill_rect_clip(76, 43, 78, d3, White);
    }

    ssd1306_SetCursor(46, 31);
    ssd1306_WriteString("SPLAT!", Font_6x8, Black);

    clip_min_y = 0;
    clip_max_y = 63;
}

#if (BMO_SPLASH_DANCE_ENABLE != 0)
static void blit_splash_region(int x0, int y0, int x1, int y1, int dx, int dy) {
    for (int y = y0; y <= y1; y++) {
        int dst_y = y + dy;
        if (dst_y < 0 || dst_y >= 64) continue;
        const uint8_t *row_ptr = &bmo_splash_bitmap[y * 16];
        for (int x = x0; x <= x1; x++) {
            if (row_ptr[x >> 3] & (0x80u >> (x & 7))) {
                int dst_x = x + dx;
                if (dst_x >= 0 && dst_x < 128) {
                    ssd1306_DrawPixel((uint8_t)dst_x, (uint8_t)dst_y, White);
                }
            }
        }
    }
}

static void draw_music_note(int x, int y) {
    if (x < 0 || x + 4 > 127 || y < 0 || y + 5 > 63) return;
    ssd1306_Line((uint8_t)(x + 2), (uint8_t)y, (uint8_t)(x + 2), (uint8_t)(y + 5), White);
    ssd1306_DrawPixel((uint8_t)(x + 3), (uint8_t)y, White);
    ssd1306_DrawPixel((uint8_t)(x + 4), (uint8_t)(y + 1), White);
    ssd1306_FillRectangle((uint8_t)x, (uint8_t)(y + 4), (uint8_t)(x + 2), (uint8_t)(y + 5), White);
}

static void draw_tug_man(bool heave, bool done, bool sweat_on) {
    line_clip(99, 60, 114, 60, White);
    if (done) {
        fill_rect_clip(104, 45, 107, 48, White);
        px_clip(105, 46, Black);
        px_clip(106, 46, Black);
        fill_rect_clip(105, 49, 106, 54, White);
        line_clip(102, 46, 104, 49, White);
        line_clip(109, 46, 107, 49, White);
        fill_rect_clip(103, 55, 104, 59, White);
        fill_rect_clip(107, 55, 108, 59, White);
        return;
    }

    line_clip(96, 52, heave ? 102 : 100, 52, White);
    if (heave) {
        fill_rect_clip(109, 45, 112, 48, White);
        px_clip(109, 46, Black);
        fill_rect_clip(108, 49, 109, 53, White);
        line_clip(107, 49, 110, 49, White);
        line_clip(101, 52, 108, 50, White);
        fill_rect_clip(100, 51, 102, 53, White);
        line_clip(107, 54, 103, 58, White);
        line_clip(108, 54, 104, 58, White);
        fill_rect_clip(101, 58, 104, 59, White);
        line_clip(108, 54, 111, 58, White);
        line_clip(109, 54, 112, 58, White);
        fill_rect_clip(110, 58, 113, 59, White);
        if (sweat_on) {
            px_clip(113, 44, White);
            px_clip(114, 46, White);
        }
    } else {
        fill_rect_clip(106, 46, 109, 49, White);
        px_clip(106, 47, Black);
        fill_rect_clip(106, 50, 107, 54, White);
        line_clip(100, 52, 106, 51, White);
        fill_rect_clip(99, 51, 101, 53, White);
        line_clip(105, 54, 103, 58, White);
        fill_rect_clip(101, 58, 103, 59, White);
        line_clip(107, 54, 109, 58, White);
        fill_rect_clip(108, 58, 110, 59, White);
    }
}

static void draw_dancing_bmo_splash(uint32_t now_ms) {
    static const int8_t body_dx_tbl[8] = { 0,  1,  1,  0,  0, -1, -1,  0};
    static const int8_t body_dy_tbl[8] = { 1, -2, -3, -1,  1, -2, -3, -1};

    uint8_t step = (uint8_t)((now_ms / 200u) % 8u);
    int dx = body_dx_tbl[step];
    int dy = body_dy_tbl[step];

    /* 1. Right-side banner: Divider + "BMO!" in Yellow + "ROBOT ONLINE" + Tug-of-war bar */
    blit_splash_region(68, 8, 72, 63, 0, 0);
    blit_splash_region(73, 9, 127, 20, 0, -5);
    blit_splash_region(73, 27, 127, 34, 0, -8);
    blit_splash_region(73, 39, 127, 46, 0, -9);

    uint32_t pct = (now_ms >= 8500u) ? 100u : ((now_ms * 100u) / 8500u);
    uint8_t bw = (uint8_t)((17u * pct) / 100u);
    ssd1306_DrawRectangle(75, 48, 95, 55, White);
    if (bw > 0u) {
        ssd1306_FillRectangle(77, 50, (uint8_t)(77u + bw - 1u), 53, White);
    }
    bool heave = ((now_ms / 320u) % 2u) == 0u;
    bool sweat = ((now_ms / 160u) % 2u) == 0u;
    draw_tug_man(heave, pct >= 100u, sweat);

    /* 2. Draw BMO 3D body chassis (x = 6..58, y = 5..51) with bounce & sway */
    blit_splash_region(6, 5, 58, 51, dx, dy);

    ssd1306_FillRectangle((uint8_t)(23 + dx), (uint8_t)(22 + dy), (uint8_t)(25 + dx), (uint8_t)(24 + dy), Black);
    ssd1306_FillRectangle((uint8_t)(16 + dx), (uint8_t)(24 + dy), (uint8_t)(21 + dx), (uint8_t)(27 + dy), Black);
    ssd1306_Line((uint8_t)(22 + dx), (uint8_t)(22 + dy), (uint8_t)(22 + dx), (uint8_t)(28 + dy), White);

    /* 3. Animate BMO's screen face */
    ssd1306_FillRectangle((uint8_t)(27 + dx), (uint8_t)(10 + dy), (uint8_t)(53 + dx), (uint8_t)(28 + dy), Black);
    int lx = 34 + dx;
    int rx = 46 + dx;
    int ey = 15 + dy;
    int mx = 40 + dx;
    int my = 22 + dy;

    if (step == 1 || step == 2 || step == 6) {
        ssd1306_Line((uint8_t)(lx - 2), (uint8_t)(ey + 1), (uint8_t)lx, (uint8_t)(ey - 1), White);
        ssd1306_Line((uint8_t)lx, (uint8_t)(ey - 1), (uint8_t)(lx + 2), (uint8_t)(ey + 1), White);
        ssd1306_Line((uint8_t)(rx - 2), (uint8_t)(ey + 1), (uint8_t)rx, (uint8_t)(ey - 1), White);
        ssd1306_Line((uint8_t)rx, (uint8_t)(ey - 1), (uint8_t)(rx + 2), (uint8_t)(ey + 1), White);
        if (step == 2) {
            ssd1306_DrawCircle((uint8_t)mx, (uint8_t)my, 2, White);
        } else {
            ssd1306_Line((uint8_t)(mx - 4), (uint8_t)(my - 1), (uint8_t)(mx + 4), (uint8_t)(my - 1), White);
            ssd1306_Line((uint8_t)(mx - 3), (uint8_t)(my + 2), (uint8_t)(mx + 3), (uint8_t)(my + 2), White);
            ssd1306_Line((uint8_t)(mx - 4), (uint8_t)my, (uint8_t)(mx - 4), (uint8_t)(my + 1), White);
            ssd1306_Line((uint8_t)(mx + 4), (uint8_t)my, (uint8_t)(mx + 4), (uint8_t)(my + 1), White);
        }
    } else if (step == 3) {
        ssd1306_Line((uint8_t)(lx - 2), (uint8_t)ey, (uint8_t)(lx + 2), (uint8_t)ey, White);
        ssd1306_FillRectangle((uint8_t)(rx - 1), (uint8_t)(ey - 1), (uint8_t)(rx + 1), (uint8_t)(ey + 1), White);
        ssd1306_Line((uint8_t)(mx - 2), (uint8_t)(my + 1), (uint8_t)(mx + 3), (uint8_t)(my + 1), White);
        ssd1306_DrawPixel((uint8_t)(mx + 4), (uint8_t)my, White);
    } else if (step == 7) {
        ssd1306_Line((uint8_t)(lx - 2), (uint8_t)ey, (uint8_t)(lx + 2), (uint8_t)ey, White);
        ssd1306_Line((uint8_t)(rx - 2), (uint8_t)ey, (uint8_t)(rx + 2), (uint8_t)ey, White);
        ssd1306_Line((uint8_t)(mx - 3), (uint8_t)(my + 1), (uint8_t)(mx + 3), (uint8_t)(my + 1), White);
        ssd1306_DrawPixel((uint8_t)(mx - 4), (uint8_t)my, White);
        ssd1306_DrawPixel((uint8_t)(mx + 4), (uint8_t)my, White);
    } else {
        int look = (step == 0) ? 1 : -1;
        ssd1306_FillRectangle((uint8_t)(lx - 1 + look), (uint8_t)(ey - 1), (uint8_t)(lx + 1 + look), (uint8_t)(ey + 1), White);
        ssd1306_FillRectangle((uint8_t)(rx - 1 + look), (uint8_t)(ey - 1), (uint8_t)(rx + 1 + look), (uint8_t)(ey + 1), White);
        ssd1306_Line((uint8_t)(mx - 3), (uint8_t)(my + 1), (uint8_t)(mx + 3), (uint8_t)(my + 1), White);
        ssd1306_DrawPixel((uint8_t)(mx - 4), (uint8_t)my, White);
        ssd1306_DrawPixel((uint8_t)(mx + 4), (uint8_t)my, White);
    }

    /* 4. Animate Left & Right Arms waving */
    int lsx = 23 + dx, lsy = 24 + dy;
    int rsx = 58 + dx, rsy = 27 + dy;

    if (step == 2 || step == 5 || step == 6) {
        draw_thick_limb(lsx, lsy, 8 + dx, 18 + dy);
        draw_thick_limb(8 + dx, 18 + dy, 2, 11 + dy);
        px_clip(1, 10 + dy, White);
        px_clip(4, 10 + dy, White);
    } else if (step == 1 || step == 3 || step == 7) {
        draw_thick_limb(lsx, lsy, 10 + dx, 25 + dy);
        draw_thick_limb(10 + dx, 25 + dy, 2, 21 + dy);
        px_clip(1, 20 + dy, White);
        px_clip(1, 23 + dy, White);
    } else {
        draw_thick_limb(lsx, lsy, 13 + dx, 29 + dy);
        draw_thick_limb(13 + dx, 29 + dy, 3, 33 + dy);
    }

    if (step == 1 || step == 2 || step == 6) {
        draw_thick_limb(rsx, rsy, 62 + dx, 22 + dy);
        draw_thick_limb(62 + dx, 22 + dy, 65, 14 + dy);
        px_clip(64, 13 + dy, White);
        px_clip(66, 14 + dy, White);
    } else if (step == 3 || step == 5 || step == 7) {
        draw_thick_limb(rsx, rsy, 63 + dx, 27 + dy);
        draw_thick_limb(63 + dx, 27 + dy, 66, 22 + dy);
    } else {
        draw_thick_limb(rsx, rsy, 63 + dx, 33 + dy);
        draw_thick_limb(63 + dx, 33 + dy, 60 + dx, 39 + dy);
    }

    /* 5. Animate Left & Right Legs */
    int lhx = 30 + dx, rhx = 48 + dx, hy = 51 + dy;
    if (step == 0 || step == 4) {
        draw_thick_limb(lhx, hy, lhx - 3, hy + 4);
        draw_thick_limb(lhx - 3, hy + 4, lhx, hy + 8);
        line_clip(lhx - 2, hy + 8, lhx + 2, hy + 8, White);
        draw_thick_limb(rhx, hy, rhx + 3, hy + 4);
        draw_thick_limb(rhx + 3, hy + 4, rhx, hy + 8);
        line_clip(rhx - 1, hy + 8, rhx + 3, hy + 8, White);
    } else if (step == 1) {
        draw_thick_limb(lhx, hy, lhx, hy + 9);
        line_clip(lhx - 2, hy + 9, lhx + 2, hy + 9, White);
        draw_thick_limb(rhx, hy, rhx + 9, hy + 4);
        line_clip(rhx + 9, hy + 4, rhx + 10, hy + 2, White);
    } else if (step == 5) {
        draw_thick_limb(lhx, hy, lhx - 9, hy + 4);
        line_clip(lhx - 9, hy + 4, lhx - 10, hy + 2, White);
        draw_thick_limb(rhx, hy, rhx, hy + 9);
        line_clip(rhx - 1, hy + 9, rhx + 3, hy + 9, White);
    } else if (step == 2 || step == 6) {
        draw_thick_limb(lhx, hy, lhx - 5, hy + 6);
        px_clip(lhx - 6, hy + 5, White);
        draw_thick_limb(rhx, hy, rhx + 5, hy + 6);
        px_clip(rhx + 6, hy + 5, White);
    } else {
        int slant = (step == 3) ? 2 : -2;
        draw_thick_limb(lhx, hy, lhx + slant, hy + 8);
        line_clip(lhx + slant - 1, hy + 8, lhx + slant + 2, hy + 8, White);
        draw_thick_limb(rhx, hy, rhx + slant, hy + 8);
        line_clip(rhx + slant - 1, hy + 8, rhx + slant + 2, hy + 8, White);
    }

    /* 6. Floating musical eighth-notes rising on right edge (x = 116..126) */
    uint32_t tick10 = now_ms / 100u;
    int ny1 = 52 - (int)(tick10 % 44u);
    int ny2 = 52 - (int)((tick10 + 22u) % 44u);
    int nx_sway = ((tick10 & 2u) != 0u) ? 1 : 0;
    draw_music_note(116 + nx_sway, ny1);
    draw_music_note(122 - nx_sway, ny2);
}
#endif

/* =========================================================================
 * MAIN SCREEN UPDATE RENDERER
 * ========================================================================= */
void BMO_Screen_Update(uint32_t now_ms) {
    if (ssd1306_IsBusy()) {
        return;
    }

    const int cx = 64;
    const int cy = 35;
    pwr_hdr_mode_t auto_pwr = get_auto_pwr_hdr_mode();

    clip_min_y = 0;
    clip_max_y = 63;
    ssd1306_Fill(Black);

    /* Automatic eye blink for default face */
    if (current_face == BMO_FACE_NORMAL) {
        if (!idle_timer_armed) {
            idle_enter_ms = now_ms;
            idle_timer_armed = true;
        }
        if (!is_blinking && (now_ms - last_blink_time > 2800u)) {
            is_blinking = 1;
            last_blink_time = now_ms;
        } else if (is_blinking && (now_ms - last_blink_time > 140u)) {
            is_blinking = 0;
            last_blink_time = now_ms;
        }
    }

    switch (current_face) {
        case BMO_FACE_NORMAL: {
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);

            const uint32_t t_angry_end = BMO_IDLE_PIE_DELAY_MS + BMO_IDLE_ANGRY_MS;
            const uint32_t t_throw_end = t_angry_end + BMO_IDLE_THROW_MS;
            const uint32_t t_splat_end = t_throw_end + BMO_IDLE_SPLAT_MS;
            const uint32_t period_ms   = t_splat_end + BMO_IDLE_WIPE_MS;
            uint32_t elapsed = (now_ms - idle_enter_ms) % period_ms;

            if (elapsed < BMO_IDLE_PIE_DELAY_MS) {
                idle_pie_throw_latched = false;
                idle_is_angry_active = false;
                if (is_blinking) {
                    ssd1306_FillRectangle(39, cy - 6, 51, cy - 4, White);
                    ssd1306_FillRectangle(77, cy - 6, 89, cy - 4, White);
                } else {
                    draw_v2_eye(45, cy - 5, 5);
                    draw_v2_eye(83, cy - 5, 5);
                }
                draw_mouth_smile(cx, cy - 2);
                draw_footer_bar(status_line, status_progress);
            } else if (elapsed < t_angry_end) {
                idle_pie_throw_latched = false;
                idle_is_angry_active = true;
                int shake_x = (((elapsed / 90u) % 2u) == 0u) ? -1 : 1;
                draw_angry_face_v2(cx, shake_x, false, now_ms);
                draw_footer_bar("PRESS START!!", BMO_SCREEN_PROGRESS_HIDDEN);
            } else if (elapsed < t_throw_end) {
                idle_is_angry_active = true;
                if (!idle_pie_throw_latched) {
                    idle_pie_throw_latched = true;
                    idle_pie_throw_triggered = true;
                }
                float t = (float)(elapsed - t_angry_end) / (float)BMO_IDLE_THROW_MS;
                float ease = t * t;
                int px = (int)lroundf(30.0f + 34.0f * ease);
                int py = (int)lroundf(50.0f - 18.0f * sinf(t * 3.1415926f * 0.65f) - 6.0f * ease);
                float scale = 0.45f + 1.45f * ease;
                draw_angry_face_v2(cx, 0, true, now_ms);
                draw_flying_pie(px, py, scale);
                draw_footer_bar("TAKE THIS!!", BMO_SCREEN_PROGRESS_HIDDEN);
            } else if (elapsed < t_splat_end) {
                idle_is_angry_active = true;
                uint32_t se = elapsed - t_throw_end;
                if (se < 140u) {
                    clip_min_y = 16;
                    clip_max_y = 53;
                    for (int a = 0; a < 8; a++) {
                        float ang = (float)a * 0.78539816f;
                        line_clip(64 + (int)lroundf(cosf(ang) * 14.0f),
                                  34 + (int)lroundf(sinf(ang) * 10.0f),
                                  64 + (int)lroundf(cosf(ang) * 28.0f),
                                  34 + (int)lroundf(sinf(ang) * 19.0f), White);
                    }
                    clip_min_y = 0;
                    clip_max_y = 63;
                }
                int drip_px = (se < 140u) ? 0 : (int)((se - 140u) / 260u);
                if (drip_px > 9) drip_px = 9;
                draw_pie_splat(drip_px);
                draw_footer_bar("Press START now!", BMO_SCREEN_PROGRESS_HIDDEN);
            } else {
                idle_is_angry_active = false;
                uint32_t we = elapsed - t_splat_end;
                int wipe_y = 16 + (int)((we * 47u) / BMO_IDLE_WIPE_MS);
                if (wipe_y > 63) wipe_y = 63;

                draw_pie_splat(9);
                draw_footer_bar("Press START now!", BMO_SCREEN_PROGRESS_HIDDEN);
                fill_rect_clip(0, 16, 127, wipe_y, Black);
                if (wipe_y > 16) {
                    clip_min_y = 16;
                    clip_max_y = wipe_y - 1;
                    draw_v2_eye(45, cy - 5, 5);
                    draw_v2_eye(83, cy - 5, 5);
                    draw_mouth_smile(cx, cy - 2);
                    clip_min_y = 0;
                    clip_max_y = 63;
                    if (wipe_y >= 61) {
                        draw_footer_bar(status_line, BMO_SCREEN_PROGRESS_HIDDEN);
                    }
                }
                fill_rect_clip(4, wipe_y, 123, (wipe_y + 1 <= 63) ? (wipe_y + 1) : 63, White);
            }
            break;
        }

        case BMO_FACE_LOOKING: {
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);
            if (now_ms - last_look_time > 70u) {
                last_look_time = now_ms;
                look_offset += look_dir;
                if (look_offset >= 6 || look_offset <= -6) {
                    look_dir = (int8_t)(-look_dir);
                }
            }
            const int ey_base = 30;
            line_clip(39 + look_offset, ey_base - 13, 50 + look_offset, ey_base - 12, White);
            line_clip(78 + look_offset, ey_base - 12, 89 + look_offset, ey_base - 13, White);
            draw_v2_eye(45 + look_offset, ey_base - 5, 5);
            draw_v2_eye(83 + look_offset, ey_base - 5, 5);
            ssd1306_DrawCircle(cx, (uint8_t)(ey_base + 8), 3, White);

            if (status_line2[0] != '\0' && status_progress == BMO_SCREEN_PROGRESS_HIDDEN) {
                draw_small_4x6_centered(48, status_line);
                draw_small_4x6_centered(56, status_line2);
            } else {
                draw_footer_bar(status_line, status_progress);
            }
            break;
        }

        case BMO_FACE_HAPPY:
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);
            draw_thick_limb(38, cy - 3, 45, cy - 9);
            draw_thick_limb(45, cy - 9, 52, cy - 3);
            draw_thick_limb(76, cy - 3, 83, cy - 9);
            draw_thick_limb(83, cy - 9, 90, cy - 3);
            ssd1306_FillRectangle(34, cy, 37, cy + 1, White);
            ssd1306_FillRectangle(91, cy, 94, cy + 1, White);
            ssd1306_FillCircle(cx, (uint8_t)(cy + 6), 8, White);
            ssd1306_FillRectangle(cx - 9, cy - 2, cx + 9, cy + 6, Black);
            ssd1306_Line(cx - 8, cy + 6, cx + 8, cy + 6, White);
            if (status_line2[0] != '\0' && status_progress == BMO_SCREEN_PROGRESS_HIDDEN) {
                draw_small_4x6_centered(48, status_line);
                draw_small_4x6_centered(56, status_line2);
            } else {
                draw_footer_bar(status_line, status_progress);
            }
            break;

        case BMO_FACE_AVOID:
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);
            draw_thick_limb(39, cy - 9, 49, cy - 5);
            draw_thick_limb(49, cy - 5, 39, cy - 1);
            draw_thick_limb(89, cy - 9, 79, cy - 5);
            draw_thick_limb(79, cy - 5, 89, cy - 1);
            ssd1306_Line(cx - 10, cy + 9, cx - 5,  cy + 6, White);
            ssd1306_Line(cx - 5,  cy + 6, cx,      cy + 9, White);
            ssd1306_Line(cx,      cy + 9, cx + 5,  cy + 6, White);
            ssd1306_Line(cx + 5,  cy + 6, cx + 10, cy + 9, White);
            draw_footer_bar(status_line, status_progress);
            break;

        case BMO_FACE_SHOCK:
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);
            ssd1306_DrawCircle(45, cy - 5, 7, White);
            ssd1306_FillCircle(45, cy - 5, 2, White);
            ssd1306_DrawCircle(83, cy - 5, 7, White);
            ssd1306_FillCircle(83, cy - 5, 2, White);
            ssd1306_DrawCircle(cx, cy + 12, 5, White);
            draw_footer_bar(status_line, status_progress);
            break;

        case BMO_FACE_WINK:
            draw_v2_header_bar(telem_state, true, auto_pwr, NULL);
            ssd1306_FillRectangle(39, cy - 6, 51, cy - 4, White);
            draw_v2_eye(83, cy - 5, 5);
            ssd1306_Line(cx - 4, cy + 10, cx + 8, cy + 10, White);
            ssd1306_DrawPixel(cx + 9, cy + 9, White);
            ssd1306_DrawPixel(cx + 10, cy + 8, White);
            draw_footer_bar(status_line, status_progress);
            break;

        case BMO_FACE_CHARGING: {
            char ma_lbl[12];
            bool full = (pwr_charge_status == 3u) || (pwr_soc_pct >= 100u);
            if (full) {
                snprintf(ma_lbl, sizeof(ma_lbl), "FULL");
            } else if (pwr_charge_ma > 0u) {
                snprintf(ma_lbl, sizeof(ma_lbl), "+%umA", (unsigned)pwr_charge_ma);
            } else {
                snprintf(ma_lbl, sizeof(ma_lbl), "WAIT");
            }
            draw_v2_header_bar("CHARGE", false, PWR_HDR_USB_BAT, ma_lbl);

            /* Sleeping curved eyes + calm mouth + rising z Z z */
            const int sy = 26;
            ssd1306_Line(39, sy - 4, 42, sy - 2, White);
            ssd1306_Line(42, sy - 2, 48, sy - 2, White);
            ssd1306_Line(48, sy - 2, 51, sy - 4, White);
            ssd1306_Line(77, sy - 4, 80, sy - 2, White);
            ssd1306_Line(80, sy - 2, 86, sy - 2, White);
            ssd1306_Line(86, sy - 2, 89, sy - 4, White);
            ssd1306_DrawCircle(cx, sy + 8, 2, White);

            uint32_t phase = (now_ms / 300u) % 4u;
            if (phase >= 1u) { ssd1306_SetCursor(96, 23);  ssd1306_WriteString("z", Font_6x8, White); }
            if (phase >= 2u) { ssd1306_SetCursor(104, 19); ssd1306_WriteString("Z", Font_6x8, White); }
            if (phase >= 3u) { ssd1306_SetCursor(113, 16); ssd1306_WriteString("z", Font_6x8, White); }

            /* Clean rounded 8-segment battery below sleeping face */
            ssd1306_DrawRectangle(6, 47, 84, 60, White);
            ssd1306_DrawPixel(6, 47, Black);
            ssd1306_DrawPixel(84, 47, Black);
            ssd1306_DrawPixel(6, 60, Black);
            ssd1306_DrawPixel(84, 60, Black);
            ssd1306_FillRectangle(85, 51, 87, 56, White);

            uint8_t full_segs = (uint8_t)(((unsigned)pwr_soc_pct * 8u) / 100u);
            bool blink_on = ((now_ms / 400u) % 2u) == 0u;
            for (uint8_t k = 0; k < 8u; k++) {
                uint8_t sx = (uint8_t)(10u + k * 9u);
                if (k < full_segs || (k == full_segs && !full && blink_on)) {
                    ssd1306_FillRectangle(sx, 50, (uint8_t)(sx + 7u), 57, White);
                }
            }

            char pct_lbl[8];
            if (full) {
                snprintf(pct_lbl, sizeof(pct_lbl), "FULL!");
            } else {
                snprintf(pct_lbl, sizeof(pct_lbl), "%u%%", (unsigned)pwr_soc_pct);
            }
            ssd1306_SetCursor(93, 50);
            ssd1306_WriteString(pct_lbl, Font_7x10, White);
            break;
        }

        case BMO_FACE_STANDBY:
            draw_v2_header_bar("VEILLE", false, PWR_HDR_USB_ICON, NULL);
            ssd1306_FillRectangle(39, cy - 6, 51, cy - 4, White);
            ssd1306_FillRectangle(77, cy - 6, 89, cy - 4, White);
            ssd1306_Line(cx - 5, cy + 8, cx + 5, cy + 8, White);
            draw_footer_bar("PWR to wake", BMO_SCREEN_PROGRESS_HIDDEN);
            break;

        case BMO_FACE_POWER_OFF:
            draw_v2_header_bar("OFF (SHIP MODE)", false, PWR_HDR_BAT, NULL);
            ssd1306_FillRectangle(39, 27, 51, 28, White);
            ssd1306_FillRectangle(77, 27, 89, 28, White);
            ssd1306_SetCursor(29, 36);
            ssd1306_WriteString("BYE BYE...", Font_7x10, White);
            draw_footer_bar("Hold PWR to wake", BMO_SCREEN_PROGRESS_HIDDEN);
            break;

        case BMO_FACE_TELEMETRY: {
            char buf[24];
            draw_v2_header_bar("TELEMETRY", false, auto_pwr, NULL);

            if (pwr_usb_connected && !pwr_has_battery) {
                ssd1306_SetCursor(4, 17);
                ssd1306_WriteString("PWR:", Font_6x8, White);
                ssd1306_SetCursor(42, 17);
                ssd1306_WriteString("USB ONLY", Font_6x8, White);
            } else {
                int v_int = (int)telem_vbat;
                int v_dec = (int)lroundf((telem_vbat - (float)v_int) * 100.0f);
                if (v_dec < 0) v_dec = -v_dec;
                if (v_dec >= 100) { v_int++; v_dec -= 100; }
                snprintf(buf, sizeof(buf), "%d.%02dV (%u%%)", v_int, v_dec, (unsigned)pwr_soc_pct);
                ssd1306_SetCursor(4, 17);
                ssd1306_WriteString("BAT:", Font_6x8, White);
                ssd1306_SetCursor(42, 17);
                ssd1306_WriteString(buf, Font_6x8, White);
            }

            ssd1306_SetCursor(4, 27);
            ssd1306_WriteString("STATE:", Font_6x8, White);
            ssd1306_SetCursor(42, 27);
            ssd1306_WriteString(telem_state, Font_6x8, White);

            snprintf(buf, sizeof(buf), "%u / %u", (unsigned)telem_cans, (unsigned)BSP_MISSION_CAN_GOAL);
            ssd1306_SetCursor(4, 37);
            ssd1306_WriteString("CANS:", Font_6x8, White);
            ssd1306_SetCursor(42, 37);
            ssd1306_WriteString(buf, Font_6x8, White);
            ssd1306_DrawRectangle(82, 38, 123, 43, White);
            uint8_t c_cnt = (telem_cans > (uint8_t)BSP_MISSION_CAN_GOAL) ? (uint8_t)BSP_MISSION_CAN_GOAL : telem_cans;
            if (c_cnt > 0u) {
                uint8_t bar_w = (uint8_t)((38u * c_cnt) / (unsigned)BSP_MISSION_CAN_GOAL);
                ssd1306_FillRectangle(84, 40, (uint8_t)(84u + bar_w - 1u), 41, White);
            }

            /* 3-cell bottom color breakdown table */
            ssd1306_DrawRectangle(2, 49, 125, 62, White);
            ssd1306_Line(37, 50, 37, 61, White);
            ssd1306_Line(85, 50, 85, 61, White);

            snprintf(buf, sizeof(buf), "RED:%u", (unsigned)telem_cans_red);
            ssd1306_SetCursor(5, 52);
            ssd1306_WriteString(buf, Font_6x8, White);

            snprintf(buf, sizeof(buf), "GREEN:%u", (unsigned)telem_cans_green);
            ssd1306_SetCursor(41, 52);
            ssd1306_WriteString(buf, Font_6x8, White);

            snprintf(buf, sizeof(buf), "BLUE:%u", (unsigned)telem_cans_blue);
            ssd1306_SetCursor(89, 52);
            ssd1306_WriteString(buf, Font_6x8, White);
            break;
        }

        case BMO_FACE_FULL_BODY:
#if (BMO_SPLASH_DANCE_ENABLE != 0)
            draw_dancing_bmo_splash(now_ms);
#else
            ssd1306_DrawBitmap(0, 0, bmo_splash_bitmap, 128, 64, White);
#endif
            break;

        case BMO_FACE_LIDAR_RADAR:
            draw_lidar_radar_map();
            break;

        default:
            current_face = BMO_FACE_NORMAL;
            break;
    }

    bsp_oled_show();
}
