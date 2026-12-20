/*
 * app.c
 *
 * Application Active Object implementation for BMO Robot.
 * Aucune dependance directe envers STM32 HAL : tout passe par bsp.h.
 */

#include "app.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include "bsp.h"
#include "app_timers.h"
#include "bmo_screen.h"

#define APP_TASK_STACK_DEPTH        512     /* en mots de 32 bits */
#define APP_EVENT_QUEUE_LENGTH      16

/*
 * Constantes originales dans le TD du cours :
 * #define APP_UI_TIMER_ID         0
 * #define APP_MISSION_TIMER_ID    1
 * Remplacees par l'enum app_timer_id_t (APP_TIMER_ANIM, APP_TIMER_STATE) dans app_timers.h.
 */

#define APP_UI_TICK_MS              100     /* Procedural animation / radar map refresh rate (10 Hz) */
#if (BSP_ARENA_TEST_BOX != 0)
#define APP_APPROACH_TIMEOUT_MS     8000    /* Return to SEARCH if can not reached within 8 s */
#define APP_DELIVER_TIMEOUT_MS      10000   /* Safety timeout while navigating to sorting zone (10 s) */
#else
#define APP_APPROACH_TIMEOUT_MS     20000   /* Longer approach timeout for 4x2 m classroom table (20 s) */
#define APP_DELIVER_TIMEOUT_MS      20000   /* Longer delivery timeout for 4x2 m classroom table (20 s) */
#endif
#define APP_COLOR_VERIFY_MS         2500    /* Max color analysis timeout (normal lock finishes in ~0.8 s) */
#define APP_GRAB_SETTLE_MS          1000    /* Gripper close settle time before moving */
#define APP_RELEASE_TIMEOUT_MS      4500    /* Safety timeout for backup */
#define APP_AVOID_TIMEOUT_MS        4500    /* Safety timeout for backup + turn away from ignored can */
#define APP_LIDAR_SPINUP_MS         1500    /* LiDAR motor spin-up settle before wall calibration */
#define APP_POWER_OFF_DELAY_MS      1000    /* Delay before cutting BATFET (allows OLED + UI_PWR alarm) */

/* =========================================================================
 * SEARCH DISPLAY MODE (Option 2)
 *  1 = Show real-time 2D LiDAR radar map (walls + locked can) during SEARCH
 *  0 = Show procedural BMO_FACE_LOOKING eye-sweep animation during SEARCH
 * ========================================================================= */
#define BMO_SEARCH_SHOW_RADAR_MAP   0

#if (BMO_SEARCH_SHOW_RADAR_MAP != 0)
    #define APP_SEARCH_FACE         BMO_FACE_LIDAR_RADAR
#else
    #define APP_SEARCH_FACE         BMO_FACE_LOOKING
#endif

/* =========================================================================
 * TERMINAL 2D ASCII RADAR MAP TOGGLE (PC HTerm + Smartphone BLE)
 *  0 = Disabled by default (saves Flash/RAM)
 *  1 = Enabled (set to 1 to test ASCII terminal map via "MAP" command)
 * ========================================================================= */
#define APP_ENABLE_TERM_MAP         1

/* Consecutive 200 ms LiDAR scans required to confirm a can lock (3 x 200 ms = 0.6 s) */
#define APP_LIDAR_LOCK_STREAK       3

#if (APP_ENABLE_TERM_MAP != 0)
/* BLE + USB Terminal 2D ASCII map streaming (2 lines/100ms tick + 800ms pause between frames) */
#define APP_TERM_MAP_PAUSE_TICKS    8
#define APP_TERM_MAP_LINES_PER_TICK 2
#endif

/* White ring-light used as a lamp for the APDS-9960 during VERIFY_COLOR.
 * Tune brightness here (0..255 per channel): raise if colors read too dark, lower if saturated. */
#define APP_COLOR_LIGHT_LEVEL       50

typedef enum {
    APP_STATE_IDLE = 0,
    APP_STATE_MAP_VIEW,         /* Persistent 2D LiDAR map viewer (entered via MAP command) */
    APP_STATE_TELEMETRY,        /* Live OLED telemetry dashboard (entered via TELEM command) */
    APP_STATE_SEARCH,           /* 360-deg LiDAR can clustering */
    APP_STATE_APPROACH,         /* Approaching locked LiDAR can until ToF < 80 mm */
    APP_STATE_VERIFY_COLOR,     /* Can in gripper (<80 mm): APDS-9960 color analysis */
    APP_STATE_GRABBING,         /* Close gripper jaws and hold */
    APP_STATE_DELIVER,          /* Navigate via 2D odometry to Red or Green sorting zone */
    APP_STATE_RELEASE,          /* Open gripper, back up to clear can */
    APP_STATE_AVOID,            /* Ignore Blue/Unknown can: leave in place, back up & turn away */
    APP_STATE_VICTORY,          /* Mission complete (3 cans processed or no cans left for 10 s) */
    APP_STATE_CHARGING,         /* Standby/USB charging mode (motors/LiDAR/5V OFF, OLED SOC) */
    APP_STATE_POWER_OFF,        /* Shutting down BATFET (Ship Mode) after short OLED/beep settle */
    APP_STATE_ERROR_LOW_BAT
} app_state_t;

typedef struct {
    TaskHandle_t  task;         /* kept in object (useful for notifications) */
    QueueHandle_t events;       /* private queue of the active object */
    app_timers_t  timers;

    app_state_t   state;
    uint32_t      next_ui_tick_ms;
    uint32_t      state_enter_ms;
    uint32_t      pose_banner_until_ms;
    uint16_t      step_counter;
    uint8_t       log_tick_div;
#if (APP_ENABLE_TERM_MAP != 0)
    uint8_t       map_tx_line;
#endif
    uint8_t       lidar_lock_streak;
    uint8_t       color_match_streak;
    int32_t       last_color_candidate;
    uint8_t       cans_collected;
    uint8_t       cans_red;
    uint8_t       cans_green;
    uint8_t       cans_blue;
    int32_t       can_color;    /* Last confirmed color (0 = NONE/unknown, 1 R, 2 G, 3 B) */
    int16_t       locked_can_angle_deg;
    uint16_t      locked_can_dist_mm;
    float         release_start_dist_mm;
    float         grab_target_advance_mm;
    float         avoid_target_hdg_deg;
    uint8_t       release_phase;
    bool          lidar_spinning_up;
    bool          idle_angry_np;
} app_t;

/* Singleton prive de l'application */
static app_t app;

static void app_task(void *unused);
static void app_handle_event(app_event_t *evt);
static void app_enter_search(void);
static void app_enter_idle(void);
static void app_enter_map_view(void);
static void app_enter_telemetry(void);
static void app_enter_verify_color(uint32_t now, int32_t tof_mm);
static void app_enter_deliver(uint32_t now);
static void app_enter_release(uint32_t now);
static void app_enter_avoid(uint32_t now, int32_t color_id);
static void app_enter_victory(const char *reason);

#if (APP_ENABLE_TERM_MAP != 0)
/* =========================================================================
 * COMPACT 34-COL 2D ASCII RADAR MAP (BLE Smartphone + PC HTerm)
 * Streamed at 2 lines per 100 ms tick (~68 B/tick) so BLE 20-byte GATT
 * packets never overflow module UART buffers and lines never wrap on phones.
 * ========================================================================= */
#define TERM_MAP_COLS           31      /* c = 0..30 (-100 cm .. +100 cm, 3 cols = 20 cm) */
#define TERM_MAP_ROWS           8       /* r = 0..7  (+80 cm front .. -60 cm rear, 1 row = 20 cm) */
#define TERM_MAP_CX             15      /* Center column (0 cm) */
#define TERM_MAP_CY             4       /* Center row (0 cm) */
#define TERM_MAP_TOTAL_LINES    (TERM_MAP_ROWS + 5)

static char term_map_lines[TERM_MAP_TOTAL_LINES][52];

static void app_send_map_line(const char *s) {
    printf("%s", s);        /* USB VCP (HTerm) when BMO_DEBUG_ENABLE == 1 */
    bsp_ble_send(s);        /* BLE UART (Serial Bluetooth Terminal on phone) */
}

static void app_build_ascii_radar_frame(uint16_t frame_id, const uint16_t *lidar_map,
                                        bool can_found, uint16_t lidar_d, int16_t lidar_a,
                                        uint16_t lidar_w, uint16_t tof_mm)
{
    char grid[TERM_MAP_ROWS][TERM_MAP_COLS + 1];
    const float deg_to_rad = 0.01745329f;

    /* 1. Initialize border walls and 20 cm reference crosshairs */
    for (int r = 0; r < TERM_MAP_ROWS; r++) {
        for (int c = 0; c < TERM_MAP_COLS; c++) {
            char ch = ' ';
            if (c == 0 || c == TERM_MAP_COLS - 1) {
                ch = '+';
            } else if (r == TERM_MAP_CY) {
                ch = ((c % 3) == 0) ? '+' : '.';
            } else if (c == TERM_MAP_CX) {
                ch = '.';
            }
            grid[r][c] = ch;
        }
        grid[r][TERM_MAP_COLS] = '\0';
    }

    /* 2. Plot all 360 live LiDAR echoes ('#') inside interior (ignoring <10cm cover glare) */
    if (lidar_map != NULL) {
        for (int deg = 0; deg < 360; deg++) {
            uint16_t d = lidar_map[deg];
            if (d >= BSP_LIDAR_MIN_DIST_MM) {
                float rad = (float)deg * deg_to_rad;
                float x_mm = sinf(rad) * (float)d;
                float y_mm = cosf(rad) * (float)d;
                int c = (int)((float)TERM_MAP_CX + (x_mm * 3.0f / 200.0f) + 1000.5f) - 1000;
                int r = (int)((float)TERM_MAP_CY - (y_mm / 200.0f) + 1000.5f) - 1000;
                if (c >= 1 && c <= TERM_MAP_COLS - 2 && r >= 0 && r < TERM_MAP_ROWS) {
                    grid[r][c] = '#';
                }
            }
        }
    }

    /* 3. Place BMO forward marker '^' at (0, 0) */
    grid[TERM_MAP_CY][TERM_MAP_CX] = '^';

    /* 4. Highlight locked CAN target as '(@)' */
    if (can_found && lidar_d > 0) {
        float rad = (float)lidar_a * deg_to_rad;
        int tc = (int)((float)TERM_MAP_CX + (sinf(rad) * (float)lidar_d * 3.0f / 200.0f) + 1000.5f) - 1000;
        int tr = (int)((float)TERM_MAP_CY - (cosf(rad) * (float)lidar_d / 200.0f) + 1000.5f) - 1000;
        if (tc >= 1 && tc <= TERM_MAP_COLS - 2 && tr >= 0 && tr < TERM_MAP_ROWS) {
            if (!(tr == TERM_MAP_CY && tc == TERM_MAP_CX)) {
                grid[tr][tc] = '@';
            }
            if (tc > 1 && !(tr == TERM_MAP_CY && (tc - 1) == TERM_MAP_CX)) {
                grid[tr][tc - 1] = '(';
            }
            if (tc < TERM_MAP_COLS - 2 && !(tr == TERM_MAP_CY && (tc + 1) == TERM_MAP_CX)) {
                grid[tr][tc + 1] = ')';
            }
        }
    }

    /* 5. Format atomic 13-line frame (<= 34 visible chars/line for smartphone screens) */
    snprintf(term_map_lines[0], sizeof(term_map_lines[0]),
             "\r\n=== BMO MAP #%u (stop = exit) ===\r\n", frame_id);

    if (can_found && lidar_d > 0) {
        snprintf(term_map_lines[1], sizeof(term_map_lines[1]),
                 "CAN %umm @ %ucm (%+d deg) ToF:%u\r\n",
                 lidar_w, (unsigned)((lidar_d + 5u) / 10u), (int)lidar_a, tof_mm);
    } else if (lidar_d > 0) {
        snprintf(term_map_lines[1], sizeof(term_map_lines[1]),
                 "WALL %ucm (W:%umm) | ToF:%umm\r\n",
                 (unsigned)((lidar_d + 5u) / 10u), lidar_w, tof_mm);
    } else {
        snprintf(term_map_lines[1], sizeof(term_map_lines[1]),
                 "SEARCHING... | ToF:%umm\r\n", tof_mm);
    }

    snprintf(term_map_lines[2], sizeof(term_map_lines[2]),
             "  +--+--+--+--+--+--+--+--+--+--+\r\n");

    for (int r = 0; r < TERM_MAP_ROWS; r++) {
        int y_cm = (TERM_MAP_CY - r) * 20;
        if (y_cm < 0) y_cm = -y_cm;
        snprintf(term_map_lines[3 + r], sizeof(term_map_lines[3 + r]),
                 "%2d%s\r\n", y_cm, grid[r]);
    }

    snprintf(term_map_lines[3 + TERM_MAP_ROWS], sizeof(term_map_lines[3 + TERM_MAP_ROWS]),
             "  +--+--+--+--+--+--+--+--+--+--+\r\n");
    snprintf(term_map_lines[4 + TERM_MAP_ROWS], sizeof(term_map_lines[4 + TERM_MAP_ROWS]),
             " 1m 80 60 40 20  0  20 40 60 80 1m\r\n");
}
#endif /* APP_ENABLE_TERM_MAP */

/* Base RGB color for a confirmed or unknown can */
static void app_get_can_rgb(int32_t color_id, uint8_t *r, uint8_t *g, uint8_t *b) {
    switch (color_id) {
        case 1:  *r = 255; *g = 25;  *b = 25;  break;   /* Red */
        case 2:  *r = 30;  *g = 235; *b = 70;  break;   /* Green */
        case 3:  *r = 30;  *g = 90;  *b = 255; break;   /* Blue */
        default: *r = 255; *g = 195; *b = 20;  break;   /* Yellow: unknown */
    }
}

static const char* app_color_short_str(int32_t color_id) {
    switch (color_id) {
        case 1:  return "RED";
        case 2:  return "GREEN";
        case 3:  return "BLUE";
        default: return "UNKNOWN";
    }
}

static float app_wrap_deg(float deg) {
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static bool app_is_start_event(const app_event_t *evt) {
    return (evt->type == EVT_BTN_USER_CLICK) ||
           (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_START);
}

static bool app_is_stop_event(const app_event_t *evt) {
    return (evt->type == EVT_BTN_USER_CLICK) ||
           (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_STOP);
}

static void app_enter_search(void) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    uint32_t now_s = bsp_get_tick_ms();
    app.state = APP_STATE_SEARCH;
    app.state_enter_ms = now_s;
    app.step_counter = 0;
    app.log_tick_div = 0;
#if (APP_ENABLE_TERM_MAP != 0)
    app.map_tx_line = 0;
#endif
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    bsp_motors_coast();
    bsp_gripper_release();
    bsp_lidar_set_motor(true);
    bsp_neopixel_set_anim(BSP_NP_SEARCH_COMET, 0, 140, 255); /* Cyan comet: search mode */
    BMO_Screen_SetFace(APP_SEARCH_FACE);
    app_timer_start(&app.timers, APP_TIMER_STATE, now_s + BSP_SEARCH_EMPTY_TIMEOUT_MS);
    bsp_ble_send("[BMO] -> SEARCH\r\n");
}

static void app_enter_victory(const char *reason) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_VICTORY;
    app.state_enter_ms = bsp_get_tick_ms();
    app.release_phase = 0;      /* 0 = return (0,0), 1 = align heading 0 deg, 2 = dance, 3 = parked */
    app.step_counter = 0;       /* Dance step tracker */
    app.lidar_spinning_up = false;
    bsp_motors_brake();
    bsp_gripper_release();
    bsp_lidar_set_motor(false);
    bsp_neopixel_set_anim(BSP_NP_VICTORY_RAINBOW, 255, 195, 20);
    BMO_Screen_SetFace(BMO_FACE_HAPPY);
    bsp_buzzer_play(BSP_SOUND_VICTORY);
    bsp_ble_send("[BMO] -> VICTORY (RETURNING HOME)\r\n");
    printf("[FSM] -> VICTORY (%s | R:%u G:%u B:%u Total:%u) -> Returning to start (0,0)\r\n",
           reason, app.cans_red, app.cans_green, app.cans_blue, app.cans_collected);
}

static void app_step_victory(uint32_t now) {
    if (app.release_phase == 0) {
        /* Phase 0: Navigate gently back to starting position (0, 0) */
        float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
        bsp_get_pose(&rx, &ry, &r_hdg);
        float dist_mm = hypotf(-rx, -ry);
        float home_hdg = atan2f(-ry, -rx) * 57.2957795f;
        float err_deg = app_wrap_deg(home_hdg - r_hdg);

        if (dist_mm <= 45.0f || (int32_t)(now - app.state_enter_ms) >= 6000) {
            bsp_motors_brake();
            app.release_phase = 1;
            app.state_enter_ms = now;
            printf("[VICTORY] Back at start (%ld, %ld) -> Aligning to 0 deg...\r\n",
                   (long)lroundf(rx), (long)lroundf(ry));
        } else if (fabsf(err_deg) > 25.0f) {
            bsp_drive_heading(0, err_deg);
        } else {
            bsp_drive_heading(100, err_deg);
        }
    } else if (app.release_phase == 1) {
        /* Phase 1: Re-align front heading back to 0 deg (initial launch orientation) */
        float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
        bsp_get_pose(&rx, &ry, &r_hdg);
        float err_deg = app_wrap_deg(0.0f - r_hdg);

        if (fabsf(err_deg) <= 8.0f || (int32_t)(now - app.state_enter_ms) >= 2500) {
            bsp_motors_brake();
            app.release_phase = 2;
            app.state_enter_ms = now;
            app.step_counter = 0;
            printf("[VICTORY] Aligned (%ld deg) -> BMO Victory Dance!\r\n", (long)lroundf(r_hdg));
        } else {
            bsp_drive_heading(0, err_deg);
        }
    } else if (app.release_phase == 2) {
        /* Phase 2: Celebration dance choreography:
         *   stage 0: turn +90 deg RIGHT
         *   stage 1: 2 gripper claps facing right (1.2 s)
         *   stage 2: turn LEFT ~185 deg across 0 to -95 deg
         *   stage 3: 2 gripper claps facing left (1.2 s)
         *   stage 4: full 360+90 deg celebratory spin back to 0 deg while clapping continuously */
        static uint8_t dance_stage = 0;
        static uint32_t stage_start_ms = 0;
        static uint16_t clap_idx = 0;
        static float spin_acc_deg = 0.0f;
        static float prev_hdg_deg = 0.0f;

        float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
        bsp_get_pose(&rx, &ry, &r_hdg);

        if (app.step_counter == 0u) {
            app.step_counter = 1u;
            dance_stage = 0u;
            stage_start_ms = now;
            clap_idx = 0u;
            spin_acc_deg = 0.0f;
            prev_hdg_deg = r_hdg;
        }

        uint32_t dt_stage = now - stage_start_ms;

        if (dance_stage == 0u) {
            /* Stage 0: Turn +90 deg right */
            float err = app_wrap_deg(90.0f - r_hdg);
            if (fabsf(err) <= 8.0f || dt_stage >= 2200u) {
                bsp_motors_brake();
                dance_stage = 1u;
                stage_start_ms = now;
                clap_idx = 0u;
            } else {
                bsp_drive_heading(0, err);
            }
        } else if (dance_stage == 1u || dance_stage == 3u) {
            /* Stage 1 & 3: 2 gripper claps (4 x 300 ms = 1.2 s) */
            bsp_motors_brake();
            if (dt_stage >= 1200u) {
                bsp_gripper_release();
                dance_stage++;
                stage_start_ms = now;
                clap_idx = 0u;
                spin_acc_deg = 0.0f;
                prev_hdg_deg = r_hdg;
            } else {
                uint16_t c = (uint16_t)(dt_stage / 300u) + 1u;
                if (c != clap_idx) {
                    clap_idx = c;
                    if ((c & 1u) != 0u) {
                        bsp_gripper_grab();
                        BMO_Screen_SetFace(BMO_FACE_HAPPY);
                    } else {
                        bsp_gripper_release();
                        BMO_Screen_SetFace(BMO_FACE_WINK);
                    }
                }
            }
        } else if (dance_stage == 2u) {
            /* Stage 2: Sweep LEFT (~185 deg) from +90 deg across 0 deg to -95 deg */
            float dh = app_wrap_deg(r_hdg - prev_hdg_deg);
            prev_hdg_deg = r_hdg;
            spin_acc_deg += fabsf(dh);
            if (spin_acc_deg >= 185.0f || dt_stage >= 3200u) {
                bsp_motors_brake();
                dance_stage = 3u;
                stage_start_ms = now;
                clap_idx = 0u;
            } else {
                bsp_motors_set_target_speed(-95.0f, 95.0f);
            }
        } else {
            /* Stage 4: Full 360 deg spin (+95 deg to end facing 0 deg) while clapping continuously */
            float dh = app_wrap_deg(r_hdg - prev_hdg_deg);
            prev_hdg_deg = r_hdg;
            spin_acc_deg += fabsf(dh);

            if (spin_acc_deg >= 450.0f || dt_stage >= 6500u) {
                bsp_motors_brake();
                bsp_motors_coast();
                bsp_motors_set_sleep(true);
                bsp_gripper_release();
                BMO_Screen_SetFace(BMO_FACE_HAPPY);
                app.release_phase = 3;
                printf("[VICTORY] Dance complete (360 spin %ld deg)! Parked at start.\r\n",
                       (long)lroundf(spin_acc_deg));
                return;
            }

            bsp_motors_set_target_speed(115.0f, -115.0f);
            uint16_t c = (uint16_t)(dt_stage / 350u) + 1u;
            if (c != clap_idx) {
                clap_idx = c;
                if ((c & 1u) != 0u) {
                    bsp_gripper_grab();
                    BMO_Screen_SetFace(BMO_FACE_HAPPY);
                } else {
                    bsp_gripper_release();
                    BMO_Screen_SetFace(BMO_FACE_WINK);
                }
            }
        }
    }
}

static void app_start_mission(uint32_t now) {
    app.cans_collected = 0;
    app.cans_red = 0;
    app.cans_green = 0;
    app.cans_blue = 0;
    bsp_motors_set_sleep(false);
    bsp_power_set_boost(true);
    bsp_lidar_set_motor(true);
    bsp_buzzer_play(BSP_SOUND_MATCH_START);
    app_enter_search();
    app.lidar_spinning_up = true;
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_LIDAR_SPINUP_MS);
}

static void app_enter_idle(void) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_IDLE;
#if (APP_ENABLE_TERM_MAP != 0)
    app.map_tx_line = 0;
#endif
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    app.idle_angry_np = false;
    bsp_gripper_release();
    bsp_motors_set_sleep(false);
    bsp_motors_coast();
    bsp_lidar_set_motor(false);
    bsp_power_set_boost(true);
    bsp_buzzer_stop();
    bsp_neopixel_set_anim(BSP_NP_IDLE_BREATHE, 0, 140, 255);
    BMO_Screen_SetFace(BMO_FACE_NORMAL);
    BMO_Screen_ResetIdleTimer(bsp_get_tick_ms());
    bsp_ble_send("[BMO] -> IDLE\r\n");
}

static void app_enter_charging(void) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_CHARGING;
    app.state_enter_ms = bsp_get_tick_ms();
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    bsp_motors_set_sleep(true);
    bsp_gripper_release();
    bsp_lidar_set_motor(false);
    bsp_power_set_boost(false);
    bsp_neopixel_set_anim(BSP_NP_CHARGING_GAUGE, 30, 235, 70);
    BMO_Screen_SetFace(bsp_power_has_battery() ? BMO_FACE_CHARGING : BMO_FACE_STANDBY);
    bsp_buzzer_play(BSP_SOUND_UI_PWR);
    bsp_ble_send("[BMO] -> CHARGING\r\n");
}

static void app_enter_power_off(uint32_t now) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_POWER_OFF;
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    bsp_motors_set_sleep(true);
    bsp_gripper_release();
    bsp_lidar_set_motor(false);
    bsp_power_set_boost(true);
    bsp_neopixel_set_anim(BSP_NP_POWER_OFF_FADE, 255, 25, 25);
    BMO_Screen_SetFace(BMO_FACE_POWER_OFF);
    bsp_buzzer_play(BSP_SOUND_UI_PWR);
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_POWER_OFF_DELAY_MS);
}

static void app_enter_map_view(void) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_MAP_VIEW;
    app.step_counter = 0;
#if (APP_ENABLE_TERM_MAP != 0)
    app.log_tick_div = APP_TERM_MAP_PAUSE_TICKS;
    app.map_tx_line = 0;
#else
    app.log_tick_div = 0;
#endif
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    bsp_motors_coast();
    bsp_gripper_release();
    bsp_lidar_set_motor(true);
    bsp_neopixel_set_anim(BSP_NP_MAP_RADAR, 0, 210, 180); /* Teal radar sweep */
    BMO_Screen_SetFace(BMO_FACE_LIDAR_RADAR);
    bsp_buzzer_play(BSP_SOUND_MAP_VIEW);
}

static void app_enter_telemetry(void) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_TELEMETRY;
    app.step_counter = 0;
    app.log_tick_div = 0;
#if (APP_ENABLE_TERM_MAP != 0)
    app.map_tx_line = 0;
#endif
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    bsp_motors_coast();
    bsp_gripper_release();
    bsp_lidar_set_motor(false);
    bsp_neopixel_set_anim(BSP_NP_IDLE_BREATHE, 0, 140, 255);
    BMO_Screen_SetFace(BMO_FACE_TELEMETRY);
    bsp_buzzer_play(BSP_SOUND_BEEP_SHORT);
    bsp_ble_send("[BMO] -> TELEMETRY\r\n");
}

static void app_enter_verify_color(uint32_t now, int32_t trigger_val) {
    app.state = APP_STATE_VERIFY_COLOR;
    app.state_enter_ms = now;
    app.step_counter = 0;
    app.log_tick_div = 0;
    app.color_match_streak = 0;
    app.last_color_candidate = 0;
    app.can_color = 0;
    bsp_motors_brake();
    /* Constant white lamp for the APDS-9960 during the whole analysis */
    bsp_neopixel_set_rgb(APP_COLOR_LIGHT_LEVEL, APP_COLOR_LIGHT_LEVEL, APP_COLOR_LIGHT_LEVEL);
    BMO_Screen_SetFace(BMO_FACE_LOOKING);
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_COLOR_VERIFY_MS);
    uint8_t prox = 0;
    bsp_get_color_raw(NULL, NULL, NULL, NULL, &prox);
    printf("[FSM] -> VERIFY_COLOR (FUSION AND: ToF_C=%ld mm < %d AND Prox=%u >= %d, analyzing APDS-9960...)\r\n",
           (long)trigger_val, BSP_TOF_GRIPPER_MM, prox, BSP_APDS_PROX_GRIPPER);
}

static void app_enter_grabbing(uint32_t now, int32_t color_id) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    app.state = APP_STATE_GRABBING;
    app.state_enter_ms = now;
    app.can_color = color_id;
    app.release_start_dist_mm = bsp_get_encoders_avg_dist_mm();
    {
        uint8_t cr, cg, cb;
        app_get_can_rgb(app.can_color, &cr, &cg, &cb);
        bsp_neopixel_set_anim(BSP_NP_GRAB_CHASE, cr, cg, cb);
    }
    BMO_Screen_SetFace(BMO_FACE_HAPPY);
    bsp_buzzer_play(BSP_SOUND_GRIP_SUCCESS);

    uint16_t tof_c = bsp_get_tof_center_mm();
    float adv = BSP_GRAB_ADVANCE_FALLBACK_MM;
    if (tof_c > 0 && tof_c < 200) {
        adv = (float)tof_c - BSP_GRAB_TARGET_TOF_MM;
        if (adv < BSP_GRAB_ADVANCE_MIN_MM) adv = BSP_GRAB_ADVANCE_MIN_MM;
        if (adv > BSP_GRAB_ADVANCE_MAX_MM) adv = BSP_GRAB_ADVANCE_MAX_MM;
    }
    app.grab_target_advance_mm = adv;

    /* Phase 0: adaptive slow creep-in so can sits deep inside the open jaws before clamping */
    app.release_phase = 0;
    bsp_motors_set_target_speed(BSP_GRAB_ADVANCE_SPEED_MM_S, BSP_GRAB_ADVANCE_SPEED_MM_S);
    printf("[GRAB] ToF_C=%u mm -> adaptive advance +%ld mm (target %ld mm)\r\n",
           tof_c, (long)lroundf(app.grab_target_advance_mm), (long)lroundf(BSP_GRAB_TARGET_TOF_MM));
}

static void app_step_grabbing(uint32_t now) {
    if (app.release_phase == 0) {
        float advanced_mm = bsp_get_encoders_avg_dist_mm() - app.release_start_dist_mm;
        if (advanced_mm >= app.grab_target_advance_mm ||
            (int32_t)(now - app.state_enter_ms) >= BSP_GRAB_ADVANCE_TIMEOUT_MS) {
            bsp_motors_brake();
            bsp_gripper_grab();
            app.release_phase = 1;
            app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_GRAB_SETTLE_MS);
            printf("[GRAB] Seated +%ld/%ld mm -> Clamping jaws!\r\n",
                   (long)lroundf(advanced_mm), (long)lroundf(app.grab_target_advance_mm));
        }
    }
}

static void app_step_approach(void) {
    uint16_t d = 0;
    int16_t a = 0;
    uint16_t tof_c = bsp_get_tof_center_mm();
    bool in_tof_capture = (tof_c > 0 && tof_c < 140);

    if (bsp_get_lidar_target(&d, &a)) {
        /* Near gripper (<14 cm ToF_C), ignore LiDAR jumping to another can off to the side */
        if (!in_tof_capture || (a >= -20 && a <= 20)) {
            app.locked_can_dist_mm = d;
            app.locked_can_angle_deg = a;
        } else {
            app.locked_can_angle_deg = 0;
        }
    } else if (in_tof_capture || app.locked_can_dist_mm < 170) {
        /* Inside LiDAR blind zone (<10-12 cm): drive straight instead of steering on a stale angle */
        app.locked_can_angle_deg = 0;
    }

    if (app.locked_can_angle_deg > BSP_APPROACH_ALIGN_DEG ||
        app.locked_can_angle_deg < -BSP_APPROACH_ALIGN_DEG) {
        bsp_drive_heading(0, (float)app.locked_can_angle_deg);
    } else {
        int16_t spd = (!in_tof_capture && app.locked_can_dist_mm > BSP_APPROACH_SLOW_DIST_MM)
                      ? BSP_APPROACH_FAST_SPEED_MM_S
                      : BSP_APPROACH_SPEED_MM_S;
        bsp_drive_heading(spd, (float)app.locked_can_angle_deg);
    }
}

static void app_enter_release(uint32_t now) {
    if (app.can_color == 1) {
        app.cans_red++;
    } else if (app.can_color == 2) {
        app.cans_green++;
    }
    app.cans_collected = (uint8_t)(app.cans_red + app.cans_green + app.cans_blue);
    app.state = APP_STATE_RELEASE;
    app.state_enter_ms = now;
    app.step_counter = 0;
    app.log_tick_div = 0;
    app.release_phase = 0;
    app.release_start_dist_mm = bsp_get_encoders_avg_dist_mm();
    bsp_motors_brake();
    bsp_gripper_release();
    bsp_ignore_can_in_front();
    bsp_neopixel_set_anim(BSP_NP_RELEASE_BREATHE, 220, 30, 220); /* Magenta breathe */
    BMO_Screen_SetFace(BMO_FACE_WINK);
    bsp_buzzer_play(BSP_SOUND_CAN_DROPPED);
    bsp_motors_set_target_speed(-100.0f, -100.0f);
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_RELEASE_TIMEOUT_MS);
    bsp_ble_send("[BMO] -> RELEASE\r\n");
}

/* Compute delivery slot inside the zone: 1st can at center (X=0), 2nd at +9 cm, 3rd at -9 cm */
static void app_get_delivery_target(int32_t color_id, float *tx_mm, float *ty_mm) {
    float zx = 0.0f, zy = 0.0f;
    bsp_get_zone_coords((uint8_t)color_id, &zx, &zy);
    uint8_t already = (color_id == 1) ? app.cans_red : app.cans_green;
    uint16_t arena_x = BSP_TABLE_LENGTH_MM;
    bsp_get_arena_size_mm(&arena_x, NULL);
    float step_x = 90.0f;
    float max_x  = 0.25f * (float)arena_x;
    if (step_x > max_x) {
        step_x = max_x;
    }
    if (already == 1u) {
        zx += step_x;
    } else if (already >= 2u) {
        zx -= step_x;
    }
    if (tx_mm != NULL) *tx_mm = zx;
    if (ty_mm != NULL) *ty_mm = zy;
}

static void app_step_deliver(uint32_t now) {
    float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
    float zx = 0.0f, zy = 0.0f;
    bsp_get_pose(&rx, &ry, &r_hdg);
    app_get_delivery_target(app.can_color, &zx, &zy);

    float dx = zx - rx;
    float dy = zy - ry;
    float dist_mm = hypotf(dx, dy);
    float target_hdg = atan2f(dy, dx) * 57.2957795f;
    float err_deg = app_wrap_deg(target_hdg - r_hdg);

    if (dist_mm <= (float)BSP_ZONE_ARRIVAL_MM) {
        app_enter_release(now);
        printf("[FSM] DELIVER -> RELEASE (Arrived at %s zone, dist=%ld mm, total=%u)\r\n",
               app_color_short_str(app.can_color), (long)lroundf(dist_mm), app.cans_collected);
    } else if (fabsf(err_deg) > 25.0f) {
        bsp_drive_heading(0, err_deg);
    } else {
        bsp_drive_heading(BSP_DELIVER_SPEED_MM_S, err_deg);
    }
}

static void app_enter_deliver(uint32_t now) {
    app.state = APP_STATE_DELIVER;
    app.state_enter_ms = now;
    app.step_counter = 0;
    app.log_tick_div = 0;
    {
        uint8_t cr, cg, cb;
        app_get_can_rgb(app.can_color, &cr, &cg, &cb);
        bsp_neopixel_set_anim(BSP_NP_DELIVER_COMET, cr, cg, cb);
    }
    BMO_Screen_SetFace(BMO_FACE_HAPPY);
    bsp_buzzer_play(BSP_SOUND_MATCH_START);
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_DELIVER_TIMEOUT_MS);
    bsp_ble_send("[BMO] -> DELIVER\r\n");
    app_step_deliver(now);
}

static void app_step_release(uint32_t now) {
    bsp_motors_set_target_speed(-100.0f, -100.0f);
    float backed_mm = app.release_start_dist_mm - bsp_get_encoders_avg_dist_mm();
    if (backed_mm >= BSP_RELEASE_BACKUP_MM || (int32_t)(now - app.state_enter_ms) >= 2200) {
        bsp_motors_brake();
        if (app.cans_collected >= BSP_MISSION_CAN_GOAL) {
            app_enter_victory("Goal reached (3 cans)");
        } else {
            app_enter_search();
            printf("[FSM] RELEASE -> SEARCH (Backed up %ld mm, resuming 360 LiDAR scan)\r\n",
                   (long)lroundf(backed_mm));
        }
    }
}

static void app_enter_avoid(uint32_t now, int32_t color_id) {
    app_timer_stop(&app.timers, APP_TIMER_STATE);
    if (color_id == 3) {
        app.cans_blue++;
        app.cans_collected = (uint8_t)(app.cans_red + app.cans_green + app.cans_blue);
    }
    app.state = APP_STATE_AVOID;
    app.can_color = color_id;
    app.state_enter_ms = now;
    app.step_counter = 0;
    app.log_tick_div = 0;
    app.release_phase = 0;
    app.release_start_dist_mm = bsp_get_encoders_avg_dist_mm();

    bsp_motors_brake();
    bsp_gripper_release();
    bsp_ignore_can_in_front();

    float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
    bsp_get_pose(&rx, &ry, &r_hdg);
    float turn_deg = (ry > 0.0f) ? -120.0f : 120.0f;
    app.avoid_target_hdg_deg = app_wrap_deg(r_hdg + turn_deg);

    {
        uint8_t cr, cg, cb;
        app_get_can_rgb(app.can_color, &cr, &cg, &cb);
        bsp_neopixel_set_anim(BSP_NP_AVOID_BLINK, cr, cg, cb);
    }
    BMO_Screen_SetFace(BMO_FACE_AVOID);
    bsp_buzzer_play(BSP_SOUND_AVOID);
    bsp_motors_set_target_speed(-100.0f, -100.0f);
    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_AVOID_TIMEOUT_MS);
    if (color_id == 3) {
        bsp_ble_send("[BMO] -> AVOID (BLUE)\r\n");
    } else {
        bsp_ble_send("[BMO] -> AVOID (UNKNOWN)\r\n");
    }
}

static void app_step_avoid(uint32_t now) {
    if (app.release_phase == 0) {
        bsp_motors_set_target_speed(-100.0f, -100.0f);
        float backed_mm = app.release_start_dist_mm - bsp_get_encoders_avg_dist_mm();
        if (backed_mm >= BSP_RELEASE_BACKUP_MM || (int32_t)(now - app.state_enter_ms) >= 2200) {
            bsp_motors_brake();
            app.release_phase = 1;
        }
    } else {
        float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
        bsp_get_pose(&rx, &ry, &r_hdg);
        float err_deg = app_wrap_deg(app.avoid_target_hdg_deg - r_hdg);
        if (fabsf(err_deg) <= 15.0f) {
            bsp_motors_brake();
            if (app.cans_collected >= BSP_MISSION_CAN_GOAL) {
                app_enter_victory("Goal reached (3 cans)");
            } else {
                app_enter_search();
                printf("[FSM] AVOID -> SEARCH (Ignored %s can cleared, resuming 360 LiDAR scan)\r\n",
                       app_color_short_str(app.can_color));
            }
        } else {
            bsp_drive_heading(0, err_deg);
        }
    }
}

void app_init(unsigned int task_priority) {
    app_timers_init(&app.timers);

    app.state = APP_STATE_IDLE;
    app.cans_collected = 0;
    app.cans_red = 0;
    app.cans_green = 0;
    app.cans_blue = 0;
    app.step_counter = 0;
    app.log_tick_div = 0;
    app.lidar_lock_streak = 0;
    app.lidar_spinning_up = false;
    app.color_match_streak = 0;
    app.last_color_candidate = 0;

    BMO_Screen_Init();
    /* Display BMO Full-Body robot artwork at startup */
    BMO_Screen_SetFace(BMO_FACE_FULL_BODY);
    BMO_Screen_Update(0);

    /* Objet actif : la file et la tache sont creees par l'objet lui-meme */
    app.events = xQueueCreate(APP_EVENT_QUEUE_LENGTH, sizeof(app_event_t));
    configASSERT(app.events != NULL);
    vQueueAddToRegistry(app.events, "APP events");

    BaseType_t ok = xTaskCreate(app_task, "APP", APP_TASK_STACK_DEPTH,
            NULL, task_priority, &app.task);
    configASSERT(ok == pdPASS);
}

/* Timeout 0 : on ne bloque jamais. Les callbacks des timers postent ici
 * depuis la tache timer de FreeRTOS : s'ils bloquaient sur une file pleine,
 * ils bloqueraient tous les autres timers. */
bool app_post_event(app_event_t evt) {
    if (app.events == NULL) {
        return false;
    }
    return xQueueSend(app.events, &evt, 0) == pdPASS;
}

bool app_post_event_from_isr(app_event_t evt) {
    if (app.events == NULL) {
        return false;
    }
    BaseType_t woken = pdFALSE;
    BaseType_t ok = xQueueSendFromISR(app.events, &evt, &woken);
    portYIELD_FROM_ISR(woken);  /* bascule tout de suite si l'app est plus prioritaire */
    return ok == pdPASS;
}

/* Boucle de l'objet actif : le seul point de blocage est xQueueReceive */
static void app_task(void *unused) {
    (void)unused;   /* app est un singleton : pas besoin de passer l'objet */
    app_event_t evt;

    /* Demarre le timer periodique d'animation de l'ecran BMO */
    uint32_t now = bsp_get_tick_ms();
    app.next_ui_tick_ms = now + APP_UI_TICK_MS;
    app_timer_start(&app.timers, APP_TIMER_ANIM, app.next_ui_tick_ms);

    /* Hold BMO full-body startup splash screen for 10.0 seconds before showing normal face */
    app_timer_start(&app.timers, APP_TIMER_STATE, now + 10000);

    for (;;) {
        /* Les timers postent EVT_TIMER depuis la tache timer de FreeRTOS :
         * l'application peut attendre indefiniment sur sa file. */
        xQueueReceive(app.events, &evt, portMAX_DELAY);
        app_handle_event(&evt);
    }
}

/* Run-to-completion: handler executes to completion and never blocks */
static void app_handle_event(app_event_t *evt) {
    uint32_t now = bsp_get_tick_ms();

    /* 1. Global high-priority event: Low Battery */
    if (evt->type == EVT_BATTERY_LOW) {
        if (app.state != APP_STATE_ERROR_LOW_BAT) {
            app.state = APP_STATE_ERROR_LOW_BAT;
            bsp_motors_brake();
            bsp_lidar_set_motor(false);
            bsp_buzzer_play(BSP_SOUND_ERROR);
            bsp_neopixel_set_anim(BSP_NP_ERROR_SOS, 255, 25, 25);
            BMO_Screen_SetFace(BMO_FACE_SHOCK);
            BMO_Screen_Update(now);
        }
        return;
    }

    /* 1b. Global PWR button (physical PA11/~QON or remote BLE "PWR"/"OFF") */
    if (evt->type == EVT_BTN_PWR_CLICK ||
        (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_PWR)) {
        if (app.state == APP_STATE_CHARGING) {
            app_enter_idle();
            printf("[FSM] CHARGING -> IDLE (Wake by PWR)\r\n");
        } else if (app.state != APP_STATE_POWER_OFF && app.state != APP_STATE_ERROR_LOW_BAT) {
            if (bsp_power_is_usb_connected()) {
                app_enter_charging();
                printf("[FSM] -> CHARGING (USB connected, PWR command)\r\n");
            } else {
                bsp_ble_send("[BMO] -> POWER_OFF (SHIP MODE)\r\n");
                app_enter_power_off(now);
                printf("[FSM] -> POWER_OFF (Battery only, entering Ship Mode)\r\n");
            }
        }
        return;
    }

    /* 2. Periodic BMO procedural face / 2D radar map refresh & closed-loop steering (10 Hz, drift-free) */
    if (evt->type == EVT_TIMER && evt->data == APP_TIMER_ANIM) {
        app.next_ui_tick_ms += APP_UI_TICK_MS;
        if ((int32_t)(now - app.next_ui_tick_ms) > 0) {
            app.next_ui_tick_ms = now + APP_UI_TICK_MS; /* resynchronize */
        }
        app_timer_start(&app.timers, APP_TIMER_ANIM, app.next_ui_tick_ms);

        /* Run 10 Hz motion control step */
        if (app.state == APP_STATE_APPROACH) {
            app_step_approach();
        } else if (app.state == APP_STATE_GRABBING) {
            app_step_grabbing(now);
        } else if (app.state == APP_STATE_DELIVER) {
            app_step_deliver(now);
        } else if (app.state == APP_STATE_RELEASE) {
            app_step_release(now);
        } else if (app.state == APP_STATE_AVOID) {
            app_step_avoid(now);
        } else if (app.state == APP_STATE_VICTORY) {
            app_step_victory(now);
        }

        float vbat = (float)bsp_get_battery_mv() / 1000.0f;
        bool has_bat = bsp_power_has_battery();
        bool usb_on  = bsp_power_is_usb_connected();
        uint8_t soc  = bsp_get_battery_soc();
        uint8_t chg  = bsp_power_get_charge_status();
        uint16_t ma  = bsp_power_get_charge_ma();
        const char *state_str = "IDLE";

        if (app.state == APP_STATE_CHARGING && !usb_on &&
            (int32_t)(now - app.state_enter_ms) >= 500) {
            app_enter_idle();
            printf("[FSM] CHARGING -> IDLE (USB unplugged, switching to battery)\r\n");
        }

        if (app.state == APP_STATE_MAP_VIEW) {
            state_str = "MAP";
            BMO_Screen_SetFace(BMO_FACE_LIDAR_RADAR);
        } else if (app.state == APP_STATE_TELEMETRY) {
            state_str = "TELEM";
            BMO_Screen_SetFace(BMO_FACE_TELEMETRY);
        } else if (app.state == APP_STATE_SEARCH) {
            state_str = "SEARCH";
            BMO_Screen_SetFace(APP_SEARCH_FACE);
        } else if (app.state == APP_STATE_APPROACH)     state_str = "APPROACH";
        else if (app.state == APP_STATE_VERIFY_COLOR)   state_str = "COLOR";
        else if (app.state == APP_STATE_GRABBING)       state_str = "GRAB";
        else if (app.state == APP_STATE_DELIVER)        state_str = "DELIVER";
        else if (app.state == APP_STATE_RELEASE)        state_str = "RELEASE";
        else if (app.state == APP_STATE_AVOID)          state_str = "AVOID";
        else if (app.state == APP_STATE_VICTORY)        state_str = "DONE";
        else if (app.state == APP_STATE_CHARGING) {
            state_str = "CHARGE";
            BMO_Screen_SetFace(has_bat ? BMO_FACE_CHARGING : BMO_FACE_STANDBY);
        } else if (app.state == APP_STATE_POWER_OFF)    state_str = "OFF";
        else if (app.state == APP_STATE_ERROR_LOW_BAT)  state_str = "LOW_BAT";

        /* Live sensor snapshot (shared by OLED UI, 2D radar map, and console logs) */
        uint16_t tof_l = 0, tof_r = 0, lidar_d = 0;
        int16_t lidar_a = 0;
        bool can_found = bsp_get_lidar_target(&lidar_d, &lidar_a);
        uint16_t lidar_w = bsp_get_lidar_target_width();
        bsp_get_tof_distances(&tof_l, &tof_r);
        uint16_t tof_c = bsp_get_tof_center_mm();

        if (!can_found) {
            app.lidar_lock_streak = 0;
        }

        const uint16_t *lidar_map = bsp_get_lidar_distances(NULL);
        BMO_Screen_SetRadarMap(lidar_map, BSP_LIDAR_MAP_ZOOM_MM,
                               can_found, lidar_d, lidar_a, lidar_w, tof_c);

        int32_t rem_ms = (int32_t)APP_COLOR_VERIFY_MS - (int32_t)(now - app.state_enter_ms);
        if (rem_ms < 0) rem_ms = 0;

        /* OLED bottom status lines, per state */
        char line[32];
        char line2[32];
        line2[0] = '\0';
        uint8_t progress = BMO_SCREEN_PROGRESS_HIDDEN;
        switch (app.state) {
            case APP_STATE_IDLE:
                snprintf(line, sizeof(line), "Press START / MAP");
                break;
            case APP_STATE_TELEMETRY:
                line[0] = '\0';
                break;
            case APP_STATE_MAP_VIEW:
            case APP_STATE_SEARCH:
                if (app.lidar_spinning_up) {
                    snprintf(line, sizeof(line), "LiDAR spinup...");
                } else if (app.state == APP_STATE_SEARCH && (int32_t)(app.pose_banner_until_ms - now) > 0) {
                    uint16_t arena_x = 0, arena_y = 0;
                    bsp_get_arena_size_mm(&arena_x, &arena_y);
                    if (bsp_pose_is_wall_calibrated()) {
                        float rx = 0.0f, ry = 0.0f;
                        bsp_get_pose(&rx, &ry, NULL);
                        snprintf(line, sizeof(line), "WALLS OK (%+d,%+d)",
                                 (int)lroundf(rx / 10.0f), (int)lroundf(ry / 10.0f));
                    } else {
                        snprintf(line, sizeof(line), "FREE MODE (0,0)");
                    }
                    snprintf(line2, sizeof(line2), "Arena %ux%ucm",
                             (unsigned)((arena_x + 5u) / 10u), (unsigned)((arena_y + 5u) / 10u));
                } else if (can_found) {
                    float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
                    bsp_get_pose(&rx, &ry, &r_hdg);
                    float rad = (r_hdg + (float)lidar_a) * 0.01745329f;
                    int tx_cm = (int)lroundf((rx + (float)lidar_d * cosf(rad)) / 10.0f);
                    int ty_cm = (int)lroundf((ry + (float)lidar_d * sinf(rad)) / 10.0f);
                    snprintf(line, sizeof(line), "%umm@%ucm (%+dd)",
                             lidar_w, (unsigned)((lidar_d + 5u) / 10u), (int)lidar_a);
                    snprintf(line2, sizeof(line2), "GO XY -> %+d,%+dcm", tx_cm, ty_cm);
                } else if (lidar_d > 0) {
                    snprintf(line, sizeof(line), "WALL DETECTED");
                } else {
                    snprintf(line, sizeof(line), "SEARCHING...");
                }
                break;
            case APP_STATE_APPROACH: {
                uint8_t prox = 0;
                bsp_get_color_raw(NULL, NULL, NULL, NULL, &prox);
                if (tof_c < 2000) snprintf(line, sizeof(line), "T:%umm P:%u", tof_c, prox);
                else              snprintf(line, sizeof(line), "Can %ucm P:%u", (unsigned)((app.locked_can_dist_mm + 5u) / 10u), prox);
                break;
            }
            case APP_STATE_VERIFY_COLOR:
                progress = (uint8_t)(100 - (rem_ms * 100) / APP_COLOR_VERIFY_MS);
                snprintf(line, sizeof(line), "%s", bsp_get_color_name());
                break;
            case APP_STATE_GRABBING:
                snprintf(line, sizeof(line), "GOT %s CAN!", app_color_short_str(app.can_color));
                break;
            case APP_STATE_DELIVER: {
                float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
                float zx = 0.0f, zy = 0.0f;
                bsp_get_pose(&rx, &ry, &r_hdg);
                app_get_delivery_target(app.can_color, &zx, &zy);
                uint16_t zdist = (uint16_t)hypotf(zx - rx, zy - ry);
                snprintf(line, sizeof(line), "To %s %ucm",
                         app_color_short_str(app.can_color), (unsigned)((zdist + 5u) / 10u));
                break;
            }
            case APP_STATE_RELEASE:
                snprintf(line, sizeof(line), "Dropped! Total %u", app.cans_collected);
                break;
            case APP_STATE_AVOID:
                snprintf(line, sizeof(line), "Skip %s can!", app_color_short_str(app.can_color));
                break;
            case APP_STATE_VICTORY:
                if (app.release_phase <= 1u) {
                    snprintf(line, sizeof(line), "GOING HOME...");
                    snprintf(line2, sizeof(line2), "Done: %u cans", app.cans_collected);
                } else if (app.release_phase == 2u) {
                    snprintf(line, sizeof(line), "BMO DANCING! :)");
                    snprintf(line2, sizeof(line2), "MISSION DONE!");
                } else {
                    snprintf(line, sizeof(line), "MISSION DONE! (%u)", app.cans_collected);
                    snprintf(line2, sizeof(line2), "Press START/STOP");
                }
                break;
            case APP_STATE_CHARGING:
                snprintf(line, sizeof(line), "PWR to wake");
                break;
            case APP_STATE_POWER_OFF:
                snprintf(line, sizeof(line), "Hold PWR to wake");
                break;
            default:
                snprintf(line, sizeof(line), "Battery LOW!");
                break;
        }
        BMO_Screen_SetStatusLine(line);
        BMO_Screen_SetStatusLine2(line2);
        BMO_Screen_SetProgress(progress);
        BMO_Screen_SetPowerInfo(soc, usb_on, has_bat, chg, ma);
        BMO_Screen_SetCanStats(app.cans_red, app.cans_green, app.cans_blue);
        BMO_Screen_SetTelemetry(vbat, app.cans_collected, state_str);
        BMO_Screen_Update(now);
        if (app.state == APP_STATE_IDLE) {
            if (BMO_Screen_ConsumePieThrowTrigger()) {
                bsp_buzzer_play(BSP_SOUND_IDLE_TART);
            }
            if (BMO_Screen_GetFace() == BMO_FACE_NORMAL) {
                bool angry = BMO_Screen_IsIdleAngry();
                if (angry != app.idle_angry_np) {
                    app.idle_angry_np = angry;
                    if (angry) {
                        bsp_neopixel_set_anim(BSP_NP_IDLE_TART, 255, 110, 0);
                    } else {
                        bsp_neopixel_set_anim(BSP_NP_IDLE_BREATHE, 0, 140, 255);
                    }
                }
            }
        }

        /* State-specific telemetry: optional BLE+USB 2D ASCII radar in MAP_VIEW, 300ms logs elsewhere */
        if (app.state == APP_STATE_MAP_VIEW) {
#if (APP_ENABLE_TERM_MAP != 0)
            if (app.map_tx_line == 0) {
                if (++app.log_tick_div >= APP_TERM_MAP_PAUSE_TICKS) {
                    app.log_tick_div = 0;
                    app.step_counter++;
                    app_build_ascii_radar_frame(app.step_counter, lidar_map, can_found,
                                                lidar_d, lidar_a, lidar_w, tof_c);
                    for (uint8_t n = 0; n < APP_TERM_MAP_LINES_PER_TICK && app.map_tx_line < TERM_MAP_TOTAL_LINES; n++) {
                        app_send_map_line(term_map_lines[app.map_tx_line++]);
                    }
                }
            } else {
                for (uint8_t n = 0; n < APP_TERM_MAP_LINES_PER_TICK && app.map_tx_line < TERM_MAP_TOTAL_LINES; n++) {
                    app_send_map_line(term_map_lines[app.map_tx_line++]);
                }
                if (app.map_tx_line >= TERM_MAP_TOTAL_LINES) {
                    app.map_tx_line = 0;
                }
            }
#endif
        } else {
            uint8_t log_period = 10u; /* 1.0 s for APPROACH / DELIVER */
            if (app.state == APP_STATE_VERIFY_COLOR) {
                log_period = 3u;      /* 300 ms (keeps >=2 step_counter verify guard) */
            } else if (app.state == APP_STATE_SEARCH) {
                log_period = can_found ? 3u : 20u; /* 300 ms on can lock, 2.0 s idle heartbeat */
            }

            if (++app.log_tick_div >= log_period) {
                app.log_tick_div = 0;

                if (app.state == APP_STATE_SEARCH && !app.lidar_spinning_up) {
                    if (can_found) {
                        app.step_counter++;
                        printf("[SEARCH #%u] CAN (%u/%u) -> %u mm @ %u cm | Angle: %+4d deg\r\n",
                               app.step_counter, app.lidar_lock_streak, APP_LIDAR_LOCK_STREAK,
                               lidar_w, (unsigned)((lidar_d + 5u) / 10u), (int)lidar_a);
                    } else {
                        int32_t s_rem_ms = (int32_t)BSP_SEARCH_EMPTY_TIMEOUT_MS - (int32_t)(now - app.state_enter_ms);
                        if (s_rem_ms < 0) s_rem_ms = 0;
                        printf("[SEARCH] Scanning... (%lds left)\r\n", (long)((s_rem_ms + 500) / 1000));
                    }
                } else if (app.state == APP_STATE_APPROACH) {
                    uint8_t prox = 0;
                    bsp_get_color_raw(NULL, NULL, NULL, NULL, &prox);
                    app.step_counter++;
                    printf("[APPROACH #%u] ToF:%umm Prox:%u LiDAR:%umm (%+dd)\r\n",
                           app.step_counter, tof_c, prox,
                           app.locked_can_dist_mm, (int)app.locked_can_angle_deg);
                } else if (app.state == APP_STATE_VERIFY_COLOR) {
                    uint16_t r = 0, g = 0, b = 0, c = 0;
                    uint8_t prox = 0;
                    bsp_get_color_raw(&r, &g, &b, &c, &prox);

                    app.step_counter++;
                    printf("[VERIFY_COLOR #%u | %ld.%lds rem] Color: %-5s (R:%3u G:%3u B:%3u C:%3u Prox:%3u) | ToF_C: %3u mm (Cliff L:%u R:%u)\r\n",
                           app.step_counter,
                           (long)(rem_ms / 1000),
                           (long)((rem_ms % 1000) / 100),
                           bsp_get_color_name(),
                           r, g, b, c, prox, tof_c, tof_l, tof_r);
                } else if (app.state == APP_STATE_DELIVER) {
                    float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
                    float zx = 0.0f, zy = 0.0f;
                    bsp_get_pose(&rx, &ry, &r_hdg);
                    app_get_delivery_target(app.can_color, &zx, &zy);
                    float dx = zx - rx;
                    float dy = zy - ry;
                    float dist_mm = hypotf(dx, dy);
                    float err_deg = app_wrap_deg(atan2f(dy, dx) * 57.2957795f - r_hdg);

                    app.step_counter++;
                    printf("[DELIVER #%u] -> %s dist:%ldmm (err:%+ldd) Pose:(%ld,%ld)\r\n",
                           app.step_counter, app_color_short_str(app.can_color),
                           (long)lroundf(dist_mm), (long)lroundf(err_deg),
                           (long)lroundf(rx), (long)lroundf(ry));
                }
            }
        }
        return;
    }

    /* 3. Global BLE/VCP utility commands (available from any state) */
    if (evt->type == EVT_BLE_CMD) {
        if (evt->data == BSP_BLE_CMD_MAP) {
            if (app.state != APP_STATE_ERROR_LOW_BAT) {
                app_enter_map_view();
                BMO_Screen_Update(now);
                printf("[FSM] -> MAP_VIEW (Persistent 2D LiDAR Map - send STOP or press BTN to exit)\r\n");
            }
            return;
        } else if (evt->data == BSP_BLE_CMD_TELEM) {
            if (app.state == APP_STATE_TELEMETRY) {
                app_enter_idle();
                printf("[FSM] TELEMETRY -> IDLE\r\n");
            } else if (app.state != APP_STATE_ERROR_LOW_BAT) {
                app_enter_telemetry();
                BMO_Screen_Update(now);
                printf("[FSM] -> TELEMETRY (OLED dashboard - send TELEM/STOP to exit)\r\n");
            }
            return;
        } else if (evt->data == BSP_BLE_CMD_STATUS) {
            float rx = 0.0f, ry = 0.0f, r_hdg = 0.0f;
            uint16_t ax = 0, ay = 0;
            bsp_get_pose(&rx, &ry, &r_hdg);
            bsp_get_arena_size_mm(&ax, &ay);
            const char *pwr_s = bsp_power_is_usb_connected()
                                ? (bsp_power_has_battery() ? "USB+BAT" : "USB")
                                : "BAT";
            char msg[160];
            snprintf(msg, sizeof(msg),
                     "[STATUS] Bat:%u%% %umV (%s) | Pose:(%ld,%ld,%ldd) | Arena:%ux%ucm(%s) | R:%u G:%u B:%u | Buzz:%s\r\n",
                     (unsigned)bsp_get_battery_soc(), (unsigned)bsp_get_battery_mv(), pwr_s,
                     (long)lroundf(rx), (long)lroundf(ry), (long)lroundf(r_hdg),
                     (unsigned)((ax + 5u) / 10u), (unsigned)((ay + 5u) / 10u),
                     bsp_pose_is_wall_calibrated() ? "WALLS" : "FREE",
                     app.cans_red, app.cans_green, app.cans_blue,
                     bsp_buzzer_is_enabled() ? "ON" : "OFF");
            printf("%s", msg);
            bsp_ble_send(msg);
            {
                uint8_t vstat = 0, flt = 0;
                uint16_t vbus_mv = 0, vsys_mv = 0;
                bsp_power_get_debug(&vstat, &vbus_mv, &vsys_mv, &flt);
                snprintf(msg, sizeof(msg),
                         "[PWR] ST:%u VBUS:%umV VSYS:%umV FLT:0x%02X\r\n",
                         (unsigned)vstat, (unsigned)vbus_mv, (unsigned)vsys_mv, (unsigned)flt);
                printf("%s", msg);
                bsp_ble_send(msg);
            }
            return;
        } else if (evt->data == BSP_BLE_CMD_BUZZ) {
            bool on = !bsp_buzzer_is_enabled();
            bsp_buzzer_set_enabled(on);
            if (on) {
                bsp_buzzer_play(BSP_SOUND_BEEP_SHORT);
            }
            const char *msg = on ? "[BMO] BUZZER: ON\r\n" : "[BMO] BUZZER: OFF\r\n";
            printf("%s", msg);
            bsp_ble_send(msg);
            return;
        } else if (evt->data == BSP_BLE_CMD_RESET) {
            app.cans_collected = 0;
            app.cans_red = 0;
            app.cans_green = 0;
            app.cans_blue = 0;
            bsp_pose_reset_and_calibrate();
            app_enter_idle();
            printf("[FSM] RESET -> IDLE (Counters & pose cleared)\r\n");
            bsp_ble_send("[BMO] RESET OK -> IDLE\r\n");
            return;
        }
    }

    /* 4. Main BMO Mission State Machine */
    switch (app.state) {
        case APP_STATE_IDLE:
            if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                app.idle_angry_np = false;
                BMO_Screen_SetFace(BMO_FACE_NORMAL);
                BMO_Screen_ResetIdleTimer(now);
                bsp_neopixel_set_anim(BSP_NP_IDLE_BREATHE, 0, 140, 255);
            } else if (app_is_start_event(evt)) {
                app_start_mission(now);
                printf("[FSM] IDLE -> SEARCH (LiDAR spin-up 1.5s then 360 can hunt)\r\n");
            } else if (evt->type == EVT_BLE_CMD) {
                if (evt->data == BSP_BLE_CMD_STOP) {
                    bsp_motors_brake();
                    bsp_motors_coast();
                    bsp_motors_set_sleep(true);
                    bsp_ble_send("[BMO] MANUAL: STOP\r\n");
                } else if (evt->data == BSP_BLE_CMD_MANUAL_FWD) {
                    bsp_motors_set_sleep(false);
                    bsp_power_set_boost(true);
                    bsp_motors_set_target_speed(120.0f, 120.0f);
                    bsp_ble_send("[BMO] MANUAL: FWD\r\n");
                } else if (evt->data == BSP_BLE_CMD_MANUAL_BWD) {
                    bsp_motors_set_sleep(false);
                    bsp_power_set_boost(true);
                    bsp_motors_set_target_speed(-120.0f, -120.0f);
                    bsp_ble_send("[BMO] MANUAL: BWD\r\n");
                } else if (evt->data == BSP_BLE_CMD_MANUAL_LFT) {
                    bsp_motors_set_sleep(false);
                    bsp_power_set_boost(true);
                    bsp_motors_set_target_speed(-90.0f, 90.0f);
                    bsp_ble_send("[BMO] MANUAL: LFT\r\n");
                } else if (evt->data == BSP_BLE_CMD_MANUAL_RGT) {
                    bsp_motors_set_sleep(false);
                    bsp_power_set_boost(true);
                    bsp_motors_set_target_speed(90.0f, -90.0f);
                    bsp_ble_send("[BMO] MANUAL: RGT\r\n");
                } else if (evt->data == BSP_BLE_CMD_GRAB) {
                    bsp_power_set_boost(true);
                    bsp_gripper_grab();
                    bsp_ble_send("[BMO] GRIPPER: CLOSED\r\n");
                } else if (evt->data == BSP_BLE_CMD_OPEN) {
                    bsp_power_set_boost(true);
                    bsp_gripper_release();
                    bsp_ble_send("[BMO] GRIPPER: OPEN\r\n");
                }
            }
            break;

        case APP_STATE_MAP_VIEW:
            /* Passive 2D map viewer: no automatic transitions until user sends STOP/BTN or START */
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] MAP_VIEW -> IDLE\r\n");
            } else if (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_START) {
                app_start_mission(now);
                printf("[FSM] MAP_VIEW -> SEARCH (Autonomous mission started)\r\n");
            }
            break;

        case APP_STATE_TELEMETRY:
            /* Passive OLED telemetry dashboard: exit via STOP/BTN/TELEM or launch with START */
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] TELEMETRY -> IDLE\r\n");
            } else if (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_START) {
                app_start_mission(now);
                printf("[FSM] TELEMETRY -> SEARCH (Autonomous mission started)\r\n");
            }
            break;

        case APP_STATE_SEARCH:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] SEARCH -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                if (app.lidar_spinning_up) {
                    app.lidar_spinning_up = false;
                    app.state_enter_ms = now;
                    app.log_tick_div = 0;
                    bsp_pose_reset_and_calibrate();
                    app.pose_banner_until_ms = now + 1500u;
                    app_timer_start(&app.timers, APP_TIMER_STATE, now + BSP_SEARCH_EMPTY_TIMEOUT_MS);
                    printf("[FSM] SEARCH: LiDAR ready, 360 can hunt active\r\n");
                } else {
                    app_enter_victory("No more cans found (10s)");
                }
            } else if (evt->type == EVT_LIDAR_TARGET && !app.lidar_spinning_up) {
                app.lidar_lock_streak++;
                if (app.lidar_lock_streak >= APP_LIDAR_LOCK_STREAK) {
                    uint16_t lidar_d = 0;
                    int16_t lidar_a = 0;
                    bsp_get_lidar_target(&lidar_d, &lidar_a);

                    app.state = APP_STATE_APPROACH;
                    app.step_counter = 0;
                    app.log_tick_div = 0;
                    app.locked_can_dist_mm = lidar_d;
                    app.locked_can_angle_deg = lidar_a;
                    bsp_neopixel_set_anim(BSP_NP_APPROACH_ARC, 255, 110, 0); /* Front orange arc */
                    BMO_Screen_SetFace(BMO_FACE_NORMAL);
                    bsp_buzzer_play(BSP_SOUND_CAN_FOUND);
                    app_step_approach();
                    app_timer_start(&app.timers, APP_TIMER_STATE, now + APP_APPROACH_TIMEOUT_MS);

                    printf("[FSM] SEARCH -> APPROACH (Can LOCKED: %u mm @ %u cm, %+d deg)\r\n",
                           bsp_get_lidar_target_width(), (unsigned)((lidar_d + 5u) / 10u), (int)lidar_a);
                }
            }
            break;

        case APP_STATE_APPROACH:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] APPROACH -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_LIDAR_TARGET) {
                app_step_approach();
            } else if (evt->type == EVT_TOF_OBJECT) {
                if (app.locked_can_angle_deg >= -(BSP_APPROACH_ALIGN_DEG + 5) &&
                    app.locked_can_angle_deg <= (BSP_APPROACH_ALIGN_DEG + 5)) {
                    app_enter_verify_color(now, evt->data);
                }
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                app_enter_search();
                printf("[FSM] APPROACH -> SEARCH (Timeout: target not reached)\r\n");
            }
            break;

        case APP_STATE_VERIFY_COLOR:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] VERIFY_COLOR -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_CAN_COLOR) {
                /* Require can still close (< 80 mm), >= 2 telemetry lines, and 2 identical matches */
                uint16_t cur_tof = bsp_get_tof_center_mm();
                if (app.step_counter >= 2 && cur_tof > 0 && cur_tof < 80) {
                    if (evt->data == app.last_color_candidate) {
                        app.color_match_streak++;
                    } else {
                        app.last_color_candidate = evt->data;
                        app.color_match_streak = 1;
                    }
                }
                if (app.color_match_streak >= 2) {
                    if (evt->data == 1 || evt->data == 2) {
                        app_enter_grabbing(now, evt->data);
                        printf("[FSM] VERIFY_COLOR -> GRABBING (Can color: %s confirmed! Gripper grab)\r\n",
                               app_color_short_str(evt->data));
                    } else {
                        app_enter_avoid(now, evt->data);
                        printf("[FSM] VERIFY_COLOR -> AVOID (Can color: %s -> leave in place)\r\n",
                               app_color_short_str(evt->data));
                    }
                }
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                /* 2.5s color timeout fallback: leave can in place for safety */
                app_enter_avoid(now, 0);
                printf("[FSM] VERIFY_COLOR -> AVOID (2.5s timeout, color UNKNOWN -> leave in place)\r\n");
            }
            break;

        case APP_STATE_GRABBING:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] GRABBING -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                app_enter_deliver(now);
                printf("[FSM] GRABBING -> DELIVER (Navigating to %s zone)\r\n",
                       app_color_short_str(app.can_color));
            }
            break;

        case APP_STATE_DELIVER:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] DELIVER -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                app_enter_release(now);
                printf("[FSM] DELIVER -> RELEASE (Delivery timeout, dropping can. Total: %u)\r\n",
                       app.cans_collected);
            }
            break;

        case APP_STATE_RELEASE:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] RELEASE -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                bsp_motors_brake();
                if (app.cans_collected >= BSP_MISSION_CAN_GOAL) {
                    app_enter_victory("Goal reached (3 cans)");
                } else {
                    app_enter_search();
                    printf("[FSM] RELEASE -> SEARCH (Timeout, resuming 360 LiDAR scan)\r\n");
                }
            }
            break;

        case APP_STATE_AVOID:
            if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] AVOID -> IDLE (Stopped by user/BLE)\r\n");
            } else if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                bsp_motors_brake();
                if (app.cans_collected >= BSP_MISSION_CAN_GOAL) {
                    app_enter_victory("Goal reached (3 cans)");
                } else {
                    app_enter_search();
                    printf("[FSM] AVOID -> SEARCH (Timeout, resuming 360 LiDAR scan)\r\n");
                }
            }
            break;

        case APP_STATE_VICTORY:
            if (evt->type == EVT_BLE_CMD && evt->data == BSP_BLE_CMD_START) {
                app_start_mission(now);
                printf("[FSM] VICTORY -> SEARCH (New autonomous mission started)\r\n");
            } else if (app_is_stop_event(evt)) {
                app_enter_idle();
                printf("[FSM] VICTORY -> IDLE\r\n");
            }
            break;

        case APP_STATE_CHARGING:
            if (app_is_start_event(evt)) {
                app_enter_idle();
                printf("[FSM] CHARGING -> IDLE (Wake by user/BLE)\r\n");
            }
            break;

        case APP_STATE_POWER_OFF:
            if (evt->type == EVT_TIMER && evt->data == APP_TIMER_STATE) {
                printf("[FSM] POWER_OFF -> Cutting BATFET (Ship Mode)\r\n");
                bsp_neopixel_clear();
                bsp_power_set_boost(false);
                bsp_power_enter_ship_mode();
            }
            break;

        case APP_STATE_ERROR_LOW_BAT:
            bsp_motors_brake();
            break;
    }
}
