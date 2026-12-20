#ifndef __BMO_SCREEN_H__
#define __BMO_SCREEN_H__

#include <stdbool.h>
#include <stdint.h>


/*
 * BMO Facial Expression States
 * Procedural geometric faces, power/telemetry screens, and 2D radar map rendered on 128x64 OLED.
 */
typedef enum {
    BMO_FACE_NORMAL = 0,   /* Default face with auto-blink & 20s idle impatience pie throw */
    BMO_FACE_LOOKING,      /* Focused eyes sweeping left/right during LiDAR search / color verify */
    BMO_FACE_HAPPY,        /* Joyful thick arch eyes with cheeks and wide smile (grab / deliver) */
    BMO_FACE_SHOCK,        /* Surprised eyes with small pupils (low battery / alert) */
    BMO_FACE_WINK,         /* Playful wink with smirk (release) */
    BMO_FACE_AVOID,        /* Skeptical > < eyes + zigzag mouth (skipping blue/unknown can) */
    BMO_FACE_TELEMETRY,    /* Diagnostics: battery/USB, total cans, R/G/B table, FSM state */
    BMO_FACE_FULL_BODY,    /* Adventure Time BMO dancing splash with tug-of-war boot bar */
    BMO_FACE_LIDAR_RADAR,  /* Real-time 2D 360-deg LiDAR map & target lock HUD */
    BMO_FACE_CHARGING,     /* USB + Battery sleeping screen with z Z z & 8-segment charge bar */
    BMO_FACE_STANDBY,      /* USB-only standby screen ("VEILLE", USB plug + "PWR to wake") */
    BMO_FACE_POWER_OFF     /* Battery-only Ship Mode farewell ("OFF (SHIP MODE)" / "BYE BYE...") */
} bmo_face_t;

/* Initialize BMO screen state (OLED hardware is initialized by bsp_init_display) */
void BMO_Screen_Init(void);

/* Set the current facial expression */
void BMO_Screen_SetFace(bmo_face_t face);

/* Return the currently active face */
bmo_face_t BMO_Screen_GetFace(void);

/* Reset the 20s IDLE impatience timer (call when returning to IDLE or after boot splash) */
void BMO_Screen_ResetIdleTimer(uint32_t now_ms);

/* Update telemetry values shown on header and telemetry screens */
void BMO_Screen_SetTelemetry(float vbat, uint8_t cans, const char* state_str);

/* Update individual can color counters for the telemetry R/G/B summary bar */
void BMO_Screen_SetCanStats(uint8_t red, uint8_t green, uint8_t blue);

/* Update hardware power status for top-right header icons and PWR screens */
void BMO_Screen_SetPowerInfo(uint8_t soc_pct,
                             bool usb_connected,
                             bool has_battery,
                             uint8_t charge_status,
                             uint16_t charge_ma);

/* Feed live 360-deg LiDAR point cloud and clustered target data to the 2D radar map */
void BMO_Screen_SetRadarMap(const uint16_t *distances_360,
                            uint16_t max_range_mm,
                            bool can_locked,
                            uint16_t obj_dist_mm,
                            int16_t obj_angle_deg,
                            uint16_t obj_width_mm,
                            uint16_t tof_mm);

/* Bottom status line shown under the face (line 1, or compact 4x6 line 1 when line 2 is set) */
void BMO_Screen_SetStatusLine(const char *text);

/* Optional second compact status line (used in SEARCH 4x6 mode, "" to disable) */
void BMO_Screen_SetStatusLine2(const char *text);

/* Bottom progress bar under the face: 0..100 %, BMO_SCREEN_PROGRESS_HIDDEN to hide */
#define BMO_SCREEN_PROGRESS_HIDDEN  0xFF
void BMO_Screen_SetProgress(uint8_t percent);

/*
 * Render current BMO face into the framebuffer and request a non-blocking
 * refresh from bsp_display_task via bsp_oled_show().
 */
void BMO_Screen_Update(uint32_t now_ms);

/* Returns true once when the 20 s idle impatience animation enters the pie-throw phase. */
bool BMO_Screen_ConsumePieThrowTrigger(void);

/* Returns true while the idle 20s impatience (angry / throw / splat) is active. */
bool BMO_Screen_IsIdleAngry(void);


#endif /* __BMO_SCREEN_H__ */
