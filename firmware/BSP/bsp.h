/*
 * bsp.h
 *
 * Board Support Package facade for BMO Robot.
 * No HAL headers or low-level register definitions are exposed to application layer.
 */

#ifndef BSP_H
#define BSP_H

#include <stdbool.h>
#include <stdint.h>

/* =========================================================================
 * LIDAR & TOF ARENA PERCEPTION PARAMETERS
 * Target cans: Slim 25cL (diam 53 mm, H 134 mm) & Sleek 33cL (diam 58 mm, H 145 mm)
 * Wide objects (> 95 mm: arena walls, legs, obstacles) are automatically rejected.
 * ========================================================================= */
#define BSP_LIDAR_SCAN_HALF_DEG     180     /* 180 = full 360-deg scan around robot */
#define BSP_LIDAR_ANGLE_OFFSET_DEG  0       /* Chassis mounting angle offset so 0 deg = robot front */
#define BSP_LIDAR_MIN_DIST_MM       100     /* Min LiDAR range in mm (filters cover glare < 10 cm) */
/* Arena preset: 1 = Zone de test X +/-35 cm / Y +/-55 cm (70 x 110 cm), 0 = Grande table de classe 400 x 200 cm (4 x 2 m) */
#define BSP_ARENA_TEST_BOX          1

#if (BSP_ARENA_TEST_BOX != 0)
#define BSP_LIDAR_MAX_DIST_MM       1600    /* Max can lock range (auto-clipped to actual arena bounds!) */
#define BSP_LIDAR_MAP_ZOOM_MM       550     /* 2D OLED map vertical radius in mm (+/-55 cm) */
#define BSP_LIDAR_CLUSTER_JUMP_MM   50      /* Depth jump (mm) to separate cans ~5 cm from walls */
#else
#define BSP_LIDAR_MAX_DIST_MM       2500    /* Max target lock distance on 4x2 m classroom table (mm) */
#define BSP_LIDAR_MAP_ZOOM_MM       1000    /* 2D OLED map vertical radius in mm (+/-1 m) */
#define BSP_LIDAR_CLUSTER_JUMP_MM   70      /* Depth jump (mm) splitting two adjacent objects */
#endif
#define BSP_LIDAR_FILTER_INSIDE_TABLE 1     /* 1 = reject cans outside measured/configured arena bounds */
#define BSP_LIDAR_MAX_GAP_DEG       2       /* Bridge up to 2 missing degrees inside one surface */
#define BSP_LIDAR_CAN_MIN_WIDTH_MM  32      /* Min apparent chord width of a can (mm) - rejects thin edges/cables */
#define BSP_LIDAR_CAN_MAX_WIDTH_MM  95      /* Max apparent chord width (> 95 mm = wall, ignored) */

/* Close-range Can-in-Gripper Fusion (strict AND: ToF_C distance + APDS-9960 IR presence) */
#define BSP_TOF_GRIPPER_MM           60      /* ToF_C max distance (mm) where can is at gripper mouth */
#define BSP_APDS_PROX_GRIPPER        180     /* APDS-9960 PDATA presence threshold (0..255, well above ~40 empty) */
#define BSP_APPROACH_ALIGN_DEG       5       /* Turn in place until heading error is within +/-5 deg */
#define BSP_APPROACH_FAST_SPEED_MM_S 140     /* Fast approach speed when can is > 30 cm away (mm/s) */
#define BSP_APPROACH_SLOW_DIST_MM    300     /* Distance (mm) below which robot slows to gentle entry speed */
#define BSP_APPROACH_SPEED_MM_S      70      /* Gentle close-range approach speed toward can (mm/s) */

/* Adaptive ToF_C seating creep-in before clamping jaws: advance = clamp(ToF_C - target, min, max)
 * target = 13.5 mm -> robot advances by (ToF_C - 13.5 mm) so the can sits deep in the cradle without pushing */
#define BSP_GRAB_TARGET_TOF_MM       13.5f    /* Target ToF_C distance (mm) inside jaws (e.g. 44 - 13.5 = +30.5 mm) */
#define BSP_GRAB_ADVANCE_MIN_MM      15.0f    /* Minimum seating advance (mm) when already very close */
#define BSP_GRAB_ADVANCE_MAX_MM      55.0f    /* Maximum seating advance (mm) when stopped near 60 mm */
#define BSP_GRAB_ADVANCE_FALLBACK_MM 25.0f    /* Fallback advance (mm) if ToF_C reading is invalid */
#define BSP_GRAB_ADVANCE_SPEED_MM_S  60.0f    /* Slow seating speed (mm/s) so the can does not tip over */
#define BSP_GRAB_ADVANCE_TIMEOUT_MS  1200     /* Max time (ms) for adaptive creep-in up to 55 mm */
#define BSP_TOF_CLIFF_MM            150     /* Downward cliff ToF threshold (mm) indicating table edge */
#define BSP_TOF_CLIFF_ENABLE        0       /* 1 = brake motors on cliff (> 150 mm), 0 = disabled */
#define BSP_BUZZER_ENABLE           0       /* 1 = buzzer audio enabled, 0 = muted (silent) */
#define BSP_NEOPIXEL_ENABLE         1       /* 1 = NeoPixel 12-LED ring enabled, 0 = off */
#define BSP_NEOPIXEL_BRIGHTNESS_PCT 50      /* Global animation brightness (0..100 %) */

/* =========================================================================
 * ROBOT KINEMATICS, 2D ODOMETRY & ARENA ZONES
 * Coordinate convention (matches LiDAR angle sign):
 *   +X = Front (0 deg), +Y = Right (+90 deg), -Y = Left (-90 deg)
 * ========================================================================= */
#define BSP_WHEELBASE_MM            153.0f  /* Calibrated effective wheelbase (mm) */
#define BSP_MOTOR_LEFT_SCALE        0.96f   /* Calibrated Left/Right speed trim (measured R/L=0.96) */
/* Universal Wall Auto-Detection Safety Window:
 * Any bordered box/table whose measured walls fall inside [MIN .. MAX] switches
 * automatically to WALLS OK (auto-measures real size & start pose, no recompile needed!).
 * Larger spaces (e.g. room walls > MAX) fall back to FREE MODE (0,0) with defaults below.
 * -> For a large classroom table (e.g. 3x2 m or 4x2 m), raise MAX_X / MAX_Y & LIDAR_MAX_DIST! */
#define BSP_WALL_AUTO_ENABLE        0       /* 1 = auto-detect bordered box/table, 0 = force FREE MODE */
#define BSP_WALL_MIN_DIST_MM        100     /* Min LiDAR distance (mm) to accept a wall */
#define BSP_WALL_MIN_SPAN_MM        300     /* Min box/table side (30 cm) to accept walls */
#define BSP_WALL_MAX_X_SPAN_MM      1700    /* Max table length X (1.70 m; set 3200/4200 for 3x2m or 4x2m) */
#define BSP_WALL_MAX_Y_SPAN_MM      1250    /* Max table width  Y (1.25 m; set 2200 for 3x2m or 4x2m) */

#define BSP_ZONE_RED_X_MM           0
#define BSP_ZONE_GREEN_X_MM         0
#if (BSP_ARENA_TEST_BOX != 0)
/* Default FREE MODE dimensions when no borders are seen: X +/-35 cm (70 cm), Y +/-55 cm (110 cm) */
#define BSP_TABLE_LENGTH_MM         700     /* Default FREE MODE length along X axis (mm) */
#define BSP_TABLE_WIDTH_MM          1100    /* Default FREE MODE width along Y axis (mm) */
#define BSP_TABLE_MARGIN_MM         20      /* Margin in FREE MODE (X: +/-33 cm, Y: +/-53 cm) */

/* Default FREE MODE sorting zones: Red = Left (-Y), Green = Right (+Y) */
#define BSP_ZONE_RED_Y_MM           (-440)
#define BSP_ZONE_GREEN_Y_MM         440
#define BSP_ZONE_RADIUS_MM          160     /* Default exclusion radius around each zone (mm) */
#define BSP_ZONE_ARRIVAL_MM         110     /* Robot-center stop distance to zone (mm) */
#define BSP_DELIVER_SPEED_MM_S      130     /* Smooth delivery speed (mm/s) */
#define BSP_RELEASE_BACKUP_MM       110.0f  /* Reverse distance after release/avoid to clear can (mm) */
#define BSP_IGNORED_CAN_RADIUS_MM   130     /* LiDAR exclusion radius around an ignored can (mm) */
#else
/* Grande table de classe / officielle : X = 400 cm (-2000..+2000 mm), Y = 200 cm (-1000..+1000 mm) */
#define BSP_TABLE_LENGTH_MM         4000    /* Default classroom table length along X axis (4 m) */
#define BSP_TABLE_WIDTH_MM          2000    /* Default classroom table width along Y axis (2 m) */
#define BSP_TABLE_MARGIN_MM         70      /* Safety margin inside table borders (mm) */

/* Default sorting zone centers relative to table origin (0, 0) in mm:
 * Red zone on the Left (-Y), Green zone on the Right (+Y) */
#define BSP_ZONE_RED_Y_MM           (-850)
#define BSP_ZONE_GREEN_Y_MM         850
#define BSP_ZONE_RADIUS_MM          220     /* Exclusion radius around each zone (mm) */
#define BSP_ZONE_ARRIVAL_MM         120     /* Robot-center stop distance to zone (mm) */
#define BSP_DELIVER_SPEED_MM_S      160     /* Delivery speed on large 4x2 m table (mm/s) */
#define BSP_RELEASE_BACKUP_MM       150.0f  /* Reverse distance after release/avoid (mm) */
#define BSP_IGNORED_CAN_RADIUS_MM   160     /* LiDAR exclusion radius around an ignored can (mm) */
#endif
#define BSP_MAX_IGNORED_CANS        8       /* Max ignored cans (Blue / Unknown) remembered per run */
#define BSP_MISSION_CAN_GOAL        3       /* Auto-finish mission once N cans are processed (R+G+B) */
#define BSP_SEARCH_EMPTY_TIMEOUT_MS 10000   /* Auto-finish mission if no can is found for 10 s in SEARCH */
#define BSP_CAN_IN_FRONT_DIST_MM    110.0f  /* Estimated robot-center-to-can distance when ToF < 80 mm */

/*
 * Initialize Board Support Package hardware and launch periodic sensor/input task.
 * Called in main() prior to vTaskStartScheduler().
 */
void bsp_init(unsigned int task_priority);

/*
 * Initialize OLED display hardware and launch asynchronous DMA display refresh task.
 * Called prior to app_init() so display framebuffer is ready.
 */
void bsp_init_display(unsigned int task_priority);

/* System uptime clock in milliseconds */
uint32_t bsp_get_tick_ms(void);

/* Status LED and NeoPixel 12-LED ring controls */
typedef enum {
    BSP_NP_OFF = 0,
    BSP_NP_SOLID,
    BSP_NP_BOOT_RAINBOW,
    BSP_NP_IDLE_BREATHE,
    BSP_NP_IDLE_TART,
    BSP_NP_MAP_RADAR,
    BSP_NP_SEARCH_COMET,
    BSP_NP_APPROACH_ARC,
    BSP_NP_GRAB_CHASE,
    BSP_NP_DELIVER_COMET,
    BSP_NP_RELEASE_BREATHE,
    BSP_NP_AVOID_BLINK,
    BSP_NP_VICTORY_RAINBOW,
    BSP_NP_CHARGING_GAUGE,
    BSP_NP_POWER_OFF_FADE,
    BSP_NP_ERROR_SOS
} bsp_neopixel_anim_t;

void bsp_neopixel_set_rgb(uint8_t r, uint8_t g, uint8_t b);
void bsp_neopixel_set_anim(bsp_neopixel_anim_t anim, uint8_t r, uint8_t g, uint8_t b);
void bsp_neopixel_clear(void);
void bsp_leds_process(void);

/* OLED 128x64 async DMA display refresh trigger */
void bsp_oled_show(void);

/* Actuators: DRV8833 dual DC motors, SER0039 gripper servo, buzzer */
void bsp_motors_set_speed(int16_t left_permille, int16_t right_permille);
void bsp_motors_set_target_speed(float left_mm_s, float right_mm_s);
void bsp_motors_brake(void);
void bsp_motors_coast(void);
void bsp_motors_set_sleep(bool sleep);
void bsp_lidar_set_motor(bool enable);
void bsp_gripper_grab(void);
void bsp_gripper_release(void);
void bsp_gripper_set_angle(uint16_t angle_deg);

/* Buzzer sound effects identifiers (1:1 with bmo_sound_t in buzzer.h) */
typedef enum {
    BSP_SOUND_NONE = 0,
    BSP_SOUND_BOOT,          /* Power-on Mario Coin + Mission Impossible */
    BSP_SOUND_CAN_FOUND,     /* Super Mario Coin */
    BSP_SOUND_GRIP_SUCCESS,  /* Super Mario Power-Up */
    BSP_SOUND_CAN_DROPPED,   /* Super Mario 1-Up */
    BSP_SOUND_ERROR,         /* Urgency Siren sweep */
    BSP_SOUND_BEEP_SHORT,    /* Crisp UI click (2500 Hz, 50 ms) */
    BSP_SOUND_MATCH_START,   /* Star Wars Imperial March Intro */
    BSP_SOUND_IDLE_TART,     /* Idle 20s Pie Throw whistle + splat */
    BSP_SOUND_AVOID,         /* Pink Panther sneaky excerpt */
    BSP_SOUND_VICTORY,       /* Doom E1M1 victory excerpt */
    BSP_SOUND_MAP_VIEW,      /* Harry Potter MAP view excerpt */
    BSP_SOUND_UI_PWR,        /* Light double-beep alarm for PWR/Ship */
    BSP_SOUND_COUNT
} bsp_sound_t;

/* Wireless BLE / VCP command identifiers forwarded via EVT_BLE_CMD */
typedef enum {
    BSP_BLE_CMD_NONE = 0,
    BSP_BLE_CMD_START,       /* "START" or "S" */
    BSP_BLE_CMD_STOP,        /* "STOP" */
    BSP_BLE_CMD_RESET,       /* "RESET" or "RST" */
    BSP_BLE_CMD_MAP,         /* "MAP" or "M" (force persistent 2D LiDAR map view) */
    BSP_BLE_CMD_MANUAL_FWD,  /* "FWD" or "F" */
    BSP_BLE_CMD_MANUAL_BWD,  /* "BWD" or "B" */
    BSP_BLE_CMD_MANUAL_LFT,  /* "LFT" or "L" */
    BSP_BLE_CMD_MANUAL_RGT,  /* "RGT" or "R" */
    BSP_BLE_CMD_PWR,         /* "PWR" or "OFF" (standby/charge on USB, Ship Mode on battery) */
    BSP_BLE_CMD_STATUS,      /* "STATUS" or "?" */
    BSP_BLE_CMD_BUZZ,        /* "BUZZ" (toggle buzzer ON/OFF at runtime) */
    BSP_BLE_CMD_GRAB,        /* "GRAB" (close gripper in IDLE) */
    BSP_BLE_CMD_OPEN,        /* "OPEN" (open gripper in IDLE) */
    BSP_BLE_CMD_TELEM,       /* "TELEM" or "T" (toggle OLED telemetry dashboard) */
    BSP_BLE_CMD_CUSTOM
} bsp_ble_cmd_t;

void bsp_buzzer_play(uint8_t sound_id);
void bsp_buzzer_stop(void);
void bsp_buzzer_set_enabled(bool enable);
bool bsp_buzzer_is_enabled(void);

/* Sensor, power management, and BLE accessors */
void bsp_get_tof_distances(uint16_t *left_mm, uint16_t *right_mm);
uint16_t bsp_get_tof_center_mm(void);
bool bsp_get_lidar_target(uint16_t *dist_mm, int16_t *angle_deg);
uint16_t bsp_get_lidar_target_width(void);
const uint16_t* bsp_get_lidar_distances(float *scan_hz);
const char* bsp_get_color_name(void);
void bsp_get_color_raw(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint8_t *prox);
uint16_t bsp_get_battery_mv(void);
uint8_t bsp_get_battery_soc(void);
void bsp_power_set_boost(bool enable);
bool bsp_power_is_usb_connected(void);
bool bsp_power_has_battery(void);
uint8_t bsp_power_get_charge_status(void);
uint16_t bsp_power_get_charge_ma(void);
void bsp_power_get_debug(uint8_t *vbus_stat, uint16_t *vbus_mv, uint16_t *vsys_mv, uint8_t *fault);
void bsp_power_enter_ship_mode(void);
void bsp_ble_send(const char *msg);

/* 2D Odometry, LiDAR Wall Auto-Calibration & Closed-Loop Steering */
void bsp_pose_reset_and_calibrate(void);
bool bsp_pose_is_wall_calibrated(void);
void bsp_get_arena_size_mm(uint16_t *length_x_mm, uint16_t *width_y_mm);
void bsp_get_pose(float *x_mm, float *y_mm, float *heading_deg);
void bsp_get_zone_coords(uint8_t color_id, float *zone_x_mm, float *zone_y_mm);
void bsp_ignore_can_in_front(void);
float bsp_get_encoders_avg_dist_mm(void);
void bsp_drive_heading(int16_t forward_mm_s, float heading_error_deg);

#endif /* BSP_H */
