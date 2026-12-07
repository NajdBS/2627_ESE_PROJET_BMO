/*
 * bsp.c
 *
 * Board Support Package implementation for BMO Robot.
 * Encapsule l'etat materiel dans le singleton prive `bsp_ctx`, gere la tache
 * temps-reel d'acquisition `bsp_task` et la tache d'affichage DMA `bsp_display_task`.
 */

#include "bsp.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "app.h"
#include "debounce.h"
#include "ssd1306.h"
#include "ssd1306_fonts.h"
#include "drv8833.h"
#include "encoder.h"
#include "servo.h"
#include "neopixel.h"
#include "vl53l0x.h"
#include "apds9960.h"
#include "mpu6050.h"
#include "ydlidar_x2.h"
#include "buzzer.h"
#include "bq27220.h"
#include "bq25896.h"
#include "ble.h"
#include "pid.h"

#define BSP_OLED_WIDTH          128
#define BSP_OLED_HEIGHT         64

static const SSD1306_Font_t *const OLED_FONT = &Font_6x8;

#define BSP_TASK_STACK_DEPTH    512     /* in 32-bit words */
#define BSP_POLL_PERIOD_MS      10      /* real-time 10 ms period (100 Hz) */
#define BSP_DISPLAY_STACK_DEPTH 256     /* in 32-bit words */

#define BSP_HEARTBEAT_PERIOD_MS 500
#define BSP_TOF_PERIOD_MS       100
#define BSP_COLOR_PERIOD_MS     200
#define BSP_POWER_PERIOD_MS     1000
#define BSP_WD_RESET_PERIOD_MS  10000   /* BQ25896 charger watchdog refresh every 10 s */

/* 100 Hz closed-loop wheel speed PI controller (outputs [-1000..+1000] per-mille to DRV8833).
 * Feedforward calibrated in SLOW_DECAY @ 20 kHz (15%->27, 40%->98, 80%->213, 100%->273 mm/s). */
#define BSP_SPEED_KP            2.5f    /* [per-mille / (mm/s)] */
#define BSP_SPEED_KI            12.0f   /* [per-mille / (mm/s) / s] */
#define BSP_SPEED_KD            0.0f    /* D disabled: encoder speed is quantized */
#define BSP_SPEED_LOG           0       /* 1 = 50 ms CSV trace on VCP, 0 = disabled */
#define BSP_SPEED_CMD_MAX       1000.0f /* PI output limit [per-mille] */

#define BSP_SPEED_ACCEL_MM_S2   500.0f  /* setpoint ramp [mm/s2] */
#define BSP_SPEED_KFF           3.4f    /* slope [per-mille / (mm/s)] */
#define BSP_SPEED_FF_OFFSET     50.0f   /* static friction offset [per-mille] */

/* Terminal PI tuning commands (V, F, B, H, KP, KI, KF, FO, ?): 0 = disabled in mission */
#define BSP_SPEED_TEST          0
#define BSP_SPEED_TEST_STEP     50.0f
#define BSP_SPEED_TEST_MAX      300.0f

/* Internal BSP Context (private singleton encapsulated in bsp.c) */
typedef struct {
    TaskHandle_t      task;             /* periodic sensor & input scanning task */
    TaskHandle_t      display_task;     /* display task: notified by I2C DMA completion ISR */
    SemaphoreHandle_t display_request;  /* given by bsp_oled_show(), taken by display task */

    /* Button debouncing state machines */
    debounce_t        deb_user_btn;
    debounce_t        deb_pwr_btn;

    /* Actuators & Audio */
    drv8833_t         motor_left;
    drv8833_t         motor_right;
    servo_t           gripper;
    buzzer_t          buzzer;

    /* Speed control loop (PI), run by bsp_task, set by APP task */
    pid_ctrl_t        pid_left;
    pid_ctrl_t        pid_right;
    volatile float    target_left_mm_s;
    volatile float    target_right_mm_s;
    volatile bool     speed_loop_on;
    float             ramp_left_mm_s;
    float             ramp_right_mm_s;

    /* Power Management (I2C1) */
    bq27220_t         fuel_gauge;
    bq25896_t         charger;

    /* Wireless BLE (USART3) & Debug VCP Command Parser (USART2) */
    ble_t             ble;
#if (BMO_DEBUG_ENABLE != 0)
    ble_t             vcp_cmd;
    bool              vcp_cmd_ok;
#endif

    /* Sensors */
    encoder_t         enc_left;
    encoder_t         enc_right;
    mpu6050_t         imu;
    vl53l0x_t         tof_left;
    vl53l0x_t         tof_right;
    vl53l0x_t         tof_center;       /* Dedicated Center Can / Gripper ToF (EXT_PB13 -> 0x32) */
    apds9960_t        color;
    ydlidar_x2_t      lidar;

    /* Cached sensor telemetry */
    uint16_t          tof_left_mm;
    uint16_t          tof_right_mm;
    uint16_t          tof_center_mm;
    apds9960_data_t   color_data;
    bmo_can_color_t   detected_color;
    uint16_t          lidar_target_dist_mm;
    int16_t           lidar_target_angle_deg;
    uint16_t          lidar_target_width_mm;
    bool              lidar_target_found;

    /* 2D Odometry & Arena boundaries */
    float             pose_x_mm;
    float             pose_y_mm;
    float             pose_heading_deg;
    float             prev_enc_left_mm;
    float             prev_enc_right_mm;
    float             prev_imu_yaw_deg;

    float             table_x_min_mm;
    float             table_x_max_mm;
    float             table_y_min_mm;
    float             table_y_max_mm;
    float             zone_red_x_mm;
    float             zone_red_y_mm;
    float             zone_green_x_mm;
    float             zone_green_y_mm;
    float             ignored_can_x_mm[BSP_MAX_IGNORED_CANS];
    float             ignored_can_y_mm[BSP_MAX_IGNORED_CANS];
    uint8_t           ignored_can_count;

    /* Subsampling timestamp counters */
    uint32_t          last_heartbeat_ms;
    uint32_t          last_tof_ms;
    uint32_t          last_color_ms;
    uint32_t          last_power_ms;
    uint32_t          last_wd_reset_ms;

    /* Hardware presence & health flags */
    bool              display_present;
    bool              motors_ok;
    bool              encoders_ok;
    bool              gripper_ok;
    bool              neopixel_ok;
    bool              imu_ok;
    bool              tof_left_ok;
    bool              tof_right_ok;
    bool              tof_center_ok;
    bool              color_ok;
    bool              lidar_ok;
    bool              buzzer_ok;
    bool              fuel_gauge_ok;
    bool              charger_ok;
    bool              ble_ok;
    bool              lidar_motor_on;
    bool              boost_desired;
} bsp_ctx_t;

static bsp_ctx_t bsp_ctx;

static void bsp_task(void *unused);
static void bsp_process(void);
static void bsp_display_task(void *unused);

static bool bsp_init_tof(vl53l0x_t *dev, GPIO_TypeDef *xshut_port, uint16_t xshut_pin,
                         uint8_t addr_8bit, const char *label) {
    HAL_GPIO_WritePin(xshut_port, xshut_pin, GPIO_PIN_SET);
    HAL_Delay(10);
    if (HAL_I2C_IsDeviceReady(&hi2c3, VL53L0X_DEFAULT_ADDRESS_8BIT, 2, 50) == HAL_OK &&
        VL53L0X_Init(dev, &hi2c3)) {
        VL53L0X_SetAddress(dev, addr_8bit);
        VL53L0X_StartContinuous(dev, 0);
        printf("[BSP] ToF %s (I2C3 0x%02X): OK\r\n", label, addr_8bit >> 1);
        return true;
    }
    printf("[BSP] ToF %s (I2C3 0x%02X): Not detected\r\n", label, addr_8bit >> 1);
    return false;
}

/* Initialize Board Support Package hardware and create periodic scanning task */
void bsp_init(unsigned int task_priority) {
    bsp_ctx_t *ctx = &bsp_ctx;
    memset(ctx, 0, sizeof(bsp_ctx_t));

    printf("\r\n========================================\r\n");
    printf("   BMO SYSTEM - BOARD SUPPORT PACKAGE   \r\n");
    printf("========================================\r\n");

    /* --- 1. Power management --- */
    /* BQ25896 charger & 5V boost | Periph: I2C1 | Addr: 0x6B | Pins: PB8 SCL, PB9 SDA */
    if (BQ25896_Init(&ctx->charger, &hi2c1) == HAL_OK) {
        (void)BQ25896_DisableWatchdog(&ctx->charger);
        ctx->boost_desired = true;
        (void)BQ25896_SetBoostMode(&ctx->charger, true);
        ctx->charger_ok = true;
        printf("[BSP] BQ25896 Charger (I2C1 0x%02X): OK (VBUS: %u mV, VBAT: %u mV, Boost 5V: ON)\r\n",
               ctx->charger.i2c_addr >> 1,
               ctx->charger.vbus_mv,
               ctx->charger.vbat_mv);
    } else {
        printf("[BSP] BQ25896 Charger (I2C1): Not detected\r\n");
    }

    /* BQ27220 fuel gauge | Periph: I2C1 | Addr: 0x55 | Pins: PB8 SCL, PB9 SDA */
    if (BQ27220_Init(&ctx->fuel_gauge, &hi2c1) == HAL_OK) {
        ctx->fuel_gauge_ok = true;
        printf("[BSP] BQ27220 Fuel Gauge (I2C1 0x55): OK (SOC: %u%%, %u mV)\r\n",
               ctx->fuel_gauge.soc_percent,
               ctx->fuel_gauge.voltage_mv);
    } else {
        printf("[BSP] BQ27220 Fuel Gauge (I2C1 0x55): Not detected\r\n");
    }

    /* --- 2. Actuators & Safe-state --- */
    /* NeoPixel 12-LED ring | Periph: TIM15_CH1 | Addr: N/A | Pins: PB14 */
    np_led_set_all_RGB(0, 0, 0);
    np_led_render();
    HAL_Delay(10);
    ctx->neopixel_ok = true;
    printf("[BSP] NeoPixel (TIM15 CH1 / PB14): OK\r\n");

    /* DRV8833 dual DC motors | Periph: TIM3_CH1..CH4 | Addr: N/A | Pins: PA6, PA7, PB0, PB1 */
    if (htim3.Instance != NULL) {
        HAL_GPIO_WritePin(MOT_nSLEEP_GPIO_Port, MOT_nSLEEP_Pin, GPIO_PIN_SET);
        DRV8833_Init(&ctx->motor_left, &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2, true);
        DRV8833_SetScale(&ctx->motor_left, BSP_MOTOR_LEFT_SCALE);
        DRV8833_Init(&ctx->motor_right, &htim3, TIM_CHANNEL_3, TIM_CHANNEL_4, false);
        DRV8833_Coast(&ctx->motor_left);
        DRV8833_Coast(&ctx->motor_right);
        ctx->motors_ok = true;
        PID_Init(&ctx->pid_left,  BSP_SPEED_KP, BSP_SPEED_KI, BSP_SPEED_KD, -BSP_SPEED_CMD_MAX, BSP_SPEED_CMD_MAX);
        PID_Init(&ctx->pid_right, BSP_SPEED_KP, BSP_SPEED_KI, BSP_SPEED_KD, -BSP_SPEED_CMD_MAX, BSP_SPEED_CMD_MAX);
        PID_SetFeedforward(&ctx->pid_left,  BSP_SPEED_KFF, BSP_SPEED_FF_OFFSET);
        PID_SetFeedforward(&ctx->pid_right, BSP_SPEED_KFF, BSP_SPEED_FF_OFFSET);
        ctx->speed_loop_on = false;
        printf("[BSP] Motors DRV8833 (TIM3 CH1..CH4): OK (Coast)\r\n");
    } else {
        printf("[BSP] Motors DRV8833: TIM3 not initialized\r\n");
    }

    /* Servo gripper | Periph: TIM8_CH1 | Addr: N/A | Pins: PC6 */
    if (SERVO_Init(&ctx->gripper, &htim8, TIM_CHANNEL_1) == HAL_OK) {
        ctx->gripper_ok = true;
        SERVO_Release(&ctx->gripper);
        printf("[BSP] Servo Gripper (TIM8 CH1 / PC6): OK (Released)\r\n");
    } else {
        printf("[BSP] Servo Gripper (TIM8 CH1 / PC6): Init error\r\n");
    }

    /* --- 3. User inputs & Feedback --- */
    /* Push buttons debouncing | Periph: GPIO | Addr: N/A | Pins: PC13 USER_BTN, PC14 PWR_BUTTON */
    debounce_init(&ctx->deb_user_btn);
    debounce_init(&ctx->deb_pwr_btn);
    ctx->deb_user_btn.was_pressed = (HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_RESET);
    ctx->deb_pwr_btn.was_pressed  = (HAL_GPIO_ReadPin(PWR_BUTTON_GPIO_Port, PWR_BUTTON_Pin) == GPIO_PIN_RESET);

    /* Passive buzzer | Periph: TIM17_CH1 | Addr: N/A | Pins: PB5 */
    if (BUZZER_Init(&ctx->buzzer, &htim17, TIM_CHANNEL_1)) {
        ctx->buzzer_ok = true;
        printf("[BSP] Buzzer (TIM17 CH1 / PB5): OK\r\n");
        BUZZER_PlaySound(&ctx->buzzer, BMO_SOUND_BOOT);
    }

    /* --- 4. Sensors --- */
    /* Quadrature encoders | Periph: TIM2 (32-bit), TIM4 (16-bit) | Addr: N/A | Pins: PA0/PA1, PB6/PB7 */
    Encoder_Init(&ctx->enc_left, &htim2, ENCODER_DEFAULT_CPR_WHEEL, ENCODER_DEFAULT_WHEEL_DIAM_MM, true);
    Encoder_Init(&ctx->enc_right, &htim4, ENCODER_DEFAULT_CPR_WHEEL, ENCODER_DEFAULT_WHEEL_DIAM_MM, false);
    ctx->encoders_ok = true;
    printf("[BSP] Encoders (TIM2 / TIM4): OK\r\n");

    /* MPU-6050 6-DOF IMU | Periph: I2C1 (PCB) or I2C3 (external) | Addr: 0x68 */
    if (MPU6050_Init(&ctx->imu, &hi2c1) || MPU6050_Init(&ctx->imu, &hi2c3)) {
        ctx->imu_ok = true;
        printf("[BSP] MPU-6050 IMU (0x68): OK\r\n");
        if (MPU6050_Calibrate(&ctx->imu, 150)) {
            printf("[BSP] MPU-6050 IMU: Calibrated (Gyro Z offset = %.2f deg/s)\r\n",
                   ctx->imu.gyro_z_offset);
        }
    } else {
        printf("[BSP] MPU-6050 IMU (I2C1/I2C3): Not detected (using encoder odometry)\r\n");
    }

    /* VL53L0X ToF Sensors Architecture:
     * - Left Cliff ToF (PC2 / XSHUT_TOF_L -> 0x30): Floor sensor pointing down on front-left.
     * - Right Cliff ToF (PC3 / XSHUT_TOF_R -> 0x31): Floor sensor pointing down on front-right.
     * - Center ToF (PB13 / EXT_PB13 -> 0x32): Dedicated Can / Gripper sensor inside jaw.
     */
    ctx->tof_left_mm   = 65535;
    ctx->tof_right_mm  = 65535;
    ctx->tof_center_mm = 65535;
    HAL_GPIO_WritePin(XSHUT_TOF_L_GPIO_Port, XSHUT_TOF_L_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XSHUT_TOF_R_GPIO_Port, XSHUT_TOF_R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EXT_PB13_GPIO_Port, EXT_PB13_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);

    ctx->tof_left_ok = bsp_init_tof(&ctx->tof_left, XSHUT_TOF_L_GPIO_Port, XSHUT_TOF_L_Pin,
                                    VL53L0X_ADDR_LEFT_8BIT, "Left Cliff (PC2)");
    ctx->tof_right_ok = bsp_init_tof(&ctx->tof_right, XSHUT_TOF_R_GPIO_Port, XSHUT_TOF_R_Pin,
                                     VL53L0X_ADDR_RIGHT_8BIT, "Right Cliff (PC3)");
    ctx->tof_center_ok = bsp_init_tof(&ctx->tof_center, EXT_PB13_GPIO_Port, EXT_PB13_Pin,
                                      VL53L0X_ADDR_CENTER_8BIT, "Center Gripper (PB13)");

    /* APDS-9960 color & proximity sensor | Periph: I2C3 | Addr: 0x39 | Pins: PC8 SCL, PC9 SDA */
    if (HAL_I2C_IsDeviceReady(&hi2c3, APDS9960_I2C_ADDR_8BIT, 2, 50) == HAL_OK) {
        if (APDS9960_Init(&ctx->color, &hi2c3)) {
            ctx->color_ok = true;
            printf("[BSP] APDS-9960 Color/Prox (I2C3 0x39): OK\r\n");
        }
    } else {
        printf("[BSP] APDS-9960 Color/Prox (I2C3 0x39): Not detected\r\n");
    }

    /* YDLIDAR X2 scanner | Periph: USART1, TIM16_CH1 (PA12 PWM) | Pins: PC5 RX */
    if (htim16.Instance != NULL) {
        HAL_TIM_PWM_Start(&htim16, TIM_CHANNEL_1);
        __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, 0);
    }
    ctx->lidar_motor_on = false;
    YDLIDAR_X2_Init(&ctx->lidar, &huart1);
    ctx->lidar.angle_offset_deg = BSP_LIDAR_ANGLE_OFFSET_DEG;
    ctx->lidar_ok = true;
    printf("[BSP] YDLIDAR X2 (USART1): OK (Motor OFF in IDLE)\r\n");

    /* --- 5. Wireless & VCP command interfaces --- */
    /* Bluetooth BLE module | Periph: USART3 | Addr: N/A | Pins: PB10 TX, PB11 RX, PA10 BLE_EN */
    if (BLE_Init(&ctx->ble, &huart3, BLE_EN_GPIO_Port, BLE_EN_Pin) == HAL_OK) {
        ctx->ble_ok = true;
        printf("[BSP] Bluetooth BLE (USART3 / PA10): OK\r\n");
    }
#if (BMO_DEBUG_ENABLE != 0)
    /* PC VCP command listener | Periph: USART2 | Commands: MAP, START, STOP */
    if (BLE_Init(&ctx->vcp_cmd, &huart2, NULL, 0) == HAL_OK) {
        ctx->vcp_cmd_ok = true;
        printf("[BSP] VCP Command Shell (USART2): Ready (send MAP, START, STOP)\r\n");
    }
#endif

    /* --- 6. Initialize default 2D pose, arena limits & sorting zones --- */
    bsp_pose_reset_and_calibrate();

    /* --- 7. FreeRTOS task --- */
    BaseType_t ok = xTaskCreate(bsp_task, "BSP", BSP_TASK_STACK_DEPTH,
            NULL, task_priority, &ctx->task);
    configASSERT(ok == pdPASS);
}

/* Initialize OLED display hardware, must be called in main() before app_init() */
void bsp_init_display(unsigned int task_priority) {
    bsp_ctx_t *ctx = &bsp_ctx;

    /* SSD1306 OLED display | Periph: I2C2 | Addr: 0x3C | Pins: PA8 SCL, PA9 SDA */
    if (HAL_OK == HAL_I2C_IsDeviceReady(&hi2c2, SSD1306_I2C_ADDR, 3, 100)) {
        ctx->display_present = true;
        /* Before scheduler starts: HAL_Delay works because HAL timebase
         * (TIM6) is at NVIC priority 0, never masked by FreeRTOS.
         * ssd1306_Init() sends initialization commands only (no pixels). */
        ssd1306_Init();
        printf("[BSP] OLED Display (SSD1306 on I2C2): OK\r\n");
    } else {
        printf("[BSP] OLED Display (I2C2): Not detected\r\n");
    }

    /* Binary semaphore: multiple requests during an ongoing DMA transfer
     * merge into a single refresh (only the latest framebuffer state matters) */
    ctx->display_request = xSemaphoreCreateBinary();
    configASSERT(ctx->display_request != NULL);
    vQueueAddToRegistry(ctx->display_request, "display request");

    BaseType_t ok = xTaskCreate(bsp_display_task, "DISPLAY", BSP_DISPLAY_STACK_DEPTH,
            NULL, task_priority, &ctx->display_task);
    configASSERT(ok == pdPASS);
}

/* Display task: waits for refresh requests, then transmits framebuffer over DMA */
static void bsp_display_task(void *unused) {
    (void)unused;
    bsp_ctx_t *ctx = &bsp_ctx;

    for (;;) {
        xSemaphoreTake(ctx->display_request, portMAX_DELAY);    /* Blocked waiting for app */
        if (ctx->display_present) {
            ssd1306_UpdateScreen();
        }
    }
}

/* Overrides the weak blocking version in ssd1306 driver: driver manages protocol,
 * BSP provides non-blocking DMA transport with task notification synchronization. */
void ssd1306_WriteData(uint8_t *buffer, size_t size) {
    configASSERT(xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED);

    if (HAL_I2C_Mem_Write_DMA(&hi2c2, SSD1306_I2C_ADDR, 0x40, 1, buffer, (uint16_t)size) != HAL_OK) {
        return;
    }
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);    /* Blocked during DMA: CPU remains 100% free */
}

/* Called from I2C2_EV_IRQHandler upon DMA transfer completion & STOP condition */
void HAL_I2C_MemTxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C2) {
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(bsp_ctx.display_task, &woken);
    portYIELD_FROM_ISR(woken);
}

/* In case of I2C error, wake display task so it does not remain deadlocked */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    HAL_I2C_MemTxCpltCallback(hi2c);
}

/* Periodic real-time BSP task (100 Hz / 10 ms rate) */
static void bsp_task(void *unused) {
    (void)unused;
    TickType_t last_wake_time = xTaskGetTickCount();

    for (;;) {
        bsp_process();
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(BSP_POLL_PERIOD_MS));
    }
}

/*
 * FUTURE OPTIMIZATION ROADMAP - HARDWARE INTERRUPT (EXTI) INTEGRATION
 * The following EXTI pins are configured in CubeMX for event-driven optimization:
 * - MOT_nFAULT   (PC0  / EXTI0)     : Instant PWM shutdown on motor stall / over-current (<1 us)
 * - MPU_INT      (PB4  / EXTI4)     : IMU raw data ready notification
 * - INT_TOF_L    (PB10 / EXTI15_10) : Left ToF distance measurement complete
 * - INT_TOF_R    (PC14 / EXTI15_10) : Right ToF distance measurement complete
 * - CHARGER_INT  (PC12 / EXTI15_10) : BQ25896 USB plug/unplug & charge fault alert
 * - COLOR_INT    (PC15 / EXTI15_10) : APDS-9960 can detected by threshold without I2C polling
 * - FG_GPOUT     (PD2  / EXTI2)     : BQ27220 critical low-battery hardware shutdown alert
 * Currently, periodic 100 Hz polling is used for stability and deterministic bringup.
 */
static float bsp_wrap_deg(float deg) {
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

typedef struct {
    uint16_t best_can_dist;
    int16_t  best_can_angle;
    uint16_t best_can_width;
    uint16_t best_any_dist;
    int16_t  best_any_angle;
    uint16_t best_any_width;
    uint16_t wall_left_mm;
    uint16_t wall_right_mm;
    uint16_t wall_front_mm;
    uint16_t wall_back_mm;
} lidar_scan_res_t;

static void bsp_eval_cluster(const bsp_ctx_t *ctx, uint16_t start_deg,
                             uint16_t first_step, uint16_t last_step,
                             uint16_t min_d, uint16_t hit_count, lidar_scan_res_t *res) {
    if (hit_count < 2 || min_d < BSP_LIDAR_MIN_DIST_MM || min_d > 2000) {
        return;
    }

    uint16_t span_deg   = (last_step - first_step) + 1;
    uint16_t width_mm   = (uint16_t)((float)min_d * (float)span_deg * 0.01745329f + 0.5f);
    uint16_t center_u16 = (uint16_t)((start_deg + (first_step + last_step) / 2) % 360);
    int16_t  center_deg = (center_u16 > 180) ? ((int16_t)center_u16 - 360) : (int16_t)center_u16;
    int16_t  abs_deg    = (center_deg < 0) ? -center_deg : center_deg;

    /* Track cardinal border walls (wide clusters) even beyond can lock range */
    if (width_mm >= BSP_WALL_MIN_WIDTH_MM) {
        if (center_deg >= -120 && center_deg <= -60 && min_d <= 1500) {
            if (res->wall_left_mm == 0 || min_d < res->wall_left_mm) {
                res->wall_left_mm = min_d;
            }
        } else if (center_deg >= 60 && center_deg <= 120 && min_d <= 1500) {
            if (res->wall_right_mm == 0 || min_d < res->wall_right_mm) {
                res->wall_right_mm = min_d;
            }
        } else if (abs_deg <= 30) {
            if (res->wall_front_mm == 0 || min_d < res->wall_front_mm) {
                res->wall_front_mm = min_d;
            }
        } else if (abs_deg >= 150) {
            if (res->wall_back_mm == 0 || min_d < res->wall_back_mm) {
                res->wall_back_mm = min_d;
            }
        }
    }

    if (abs_deg > BSP_LIDAR_SCAN_HALF_DEG || min_d > BSP_LIDAR_MAX_DIST_MM) {
        return;
    }

    if (min_d < res->best_any_dist) {
        res->best_any_dist  = min_d;
        res->best_any_angle = center_deg;
        res->best_any_width = width_mm;
    }

    bool is_can = (width_mm >= BSP_LIDAR_CAN_MIN_WIDTH_MM) &&
                  (width_mm <= BSP_LIDAR_CAN_MAX_WIDTH_MM);
    if (is_can) {
        float world_rad = (ctx->pose_heading_deg + (float)center_deg) * 0.01745329f;
        float can_x = ctx->pose_x_mm + (float)min_d * cosf(world_rad);
        float can_y = ctx->pose_y_mm + (float)min_d * sinf(world_rad);

        bool in_red_zone = hypotf(can_x - ctx->zone_red_x_mm,
                                  can_y - ctx->zone_red_y_mm) <= (float)BSP_ZONE_RADIUS_MM;
        bool in_green_zone = hypotf(can_x - ctx->zone_green_x_mm,
                                    can_y - ctx->zone_green_y_mm) <= (float)BSP_ZONE_RADIUS_MM;
        bool inside_table = (can_x >= ctx->table_x_min_mm + (float)BSP_TABLE_MARGIN_MM) &&
                            (can_x <= ctx->table_x_max_mm - (float)BSP_TABLE_MARGIN_MM) &&
                            (can_y >= ctx->table_y_min_mm + (float)BSP_TABLE_MARGIN_MM) &&
                            (can_y <= ctx->table_y_max_mm - (float)BSP_TABLE_MARGIN_MM);
        bool is_ignored = false;
        for (uint8_t i = 0; i < ctx->ignored_can_count; i++) {
            if (hypotf(can_x - ctx->ignored_can_x_mm[i],
                       can_y - ctx->ignored_can_y_mm[i]) <= (float)BSP_IGNORED_CAN_RADIUS_MM) {
                is_ignored = true;
                break;
            }
        }

        if (!in_red_zone && !in_green_zone && inside_table && !is_ignored && min_d < res->best_can_dist) {
            res->best_can_dist  = min_d;
            res->best_can_angle = center_deg;
            res->best_can_width = width_mm;
        }
    }
}

/* Segment 360-deg LiDAR point cloud into clusters and collect walls + closest valid can */
static void bsp_lidar_scan_clusters(const bsp_ctx_t *ctx, lidar_scan_res_t *res) {
    res->best_can_dist  = 65535;
    res->best_can_angle = 0;
    res->best_can_width = 0;
    res->best_any_dist  = 65535;
    res->best_any_angle = 0;
    res->best_any_width = 0;
    res->wall_left_mm   = 0;
    res->wall_right_mm  = 0;
    res->wall_front_mm  = 0;
    res->wall_back_mm   = 0;

    /* 1. Find a clean angular seam (empty ray or depth jump) so no wall is cut at 0 deg */
    uint16_t start_deg = 0;
    for (uint16_t i = 0; i < 360; i++) {
        uint16_t prev  = (i == 0) ? 359 : (i - 1);
        uint16_t d_cur = ctx->lidar.distances[i];
        uint16_t d_prv = ctx->lidar.distances[prev];
        if (d_cur < BSP_LIDAR_MIN_DIST_MM) d_cur = 0;
        if (d_prv < BSP_LIDAR_MIN_DIST_MM) d_prv = 0;
        uint16_t diff  = (d_cur > d_prv) ? (d_cur - d_prv) : (d_prv - d_cur);
        if (d_cur == 0 || d_prv == 0 || diff > BSP_LIDAR_CLUSTER_JUMP_MM) {
            start_deg = i;
            break;
        }
    }

    /* 2. Walk 360 degrees (step == 360 flushes the final open cluster) */
    bool     in_cluster = false;
    uint16_t first_step = 0;
    uint16_t last_step  = 0;
    uint16_t last_d     = 0;
    uint16_t min_d      = 65535;
    uint16_t hit_count  = 0;
    uint8_t  gap_count  = 0;

    for (uint16_t step = 0; step <= 360; step++) {
        uint16_t d = (step < 360) ? ctx->lidar.distances[(start_deg + step) % 360] : 0;
        if (d < BSP_LIDAR_MIN_DIST_MM) d = 0;

        if (step < 360 && d > 0) {
            if (!in_cluster) {
                in_cluster = true;
                first_step = step;
                last_step  = step;
                last_d     = d;
                min_d      = d;
                hit_count  = 1;
                gap_count  = 0;
            } else {
                uint16_t diff = (d > last_d) ? (d - last_d) : (last_d - d);
                if (diff <= BSP_LIDAR_CLUSTER_JUMP_MM) {
                    last_step = step;
                    last_d    = d;
                    if (d < min_d) min_d = d;
                    hit_count++;
                    gap_count = 0;
                } else {
                    /* Depth discontinuity (e.g. can edge in front of arena wall) */
                    bsp_eval_cluster(ctx, start_deg, first_step, last_step, min_d, hit_count, res);
                    first_step = step;
                    last_step  = step;
                    last_d     = d;
                    min_d      = d;
                    hit_count  = 1;
                    gap_count  = 0;
                }
            }
        } else if (in_cluster) {
            if (step < 360 && gap_count < BSP_LIDAR_MAX_GAP_DEG) {
                gap_count++;
            } else {
                bsp_eval_cluster(ctx, start_deg, first_step, last_step, min_d, hit_count, res);
                in_cluster = false;
            }
        }
    }
}

/* Isolate cylindrical cans outside sorting zones and arena borders */
static void bsp_lidar_cluster_scan(bsp_ctx_t *ctx) {
    lidar_scan_res_t res;
    bsp_lidar_scan_clusters(ctx, &res);

    /* 3. Publish closest valid can (or closest ignored obstacle for live diagnostics) */
    if (res.best_can_dist <= BSP_LIDAR_MAX_DIST_MM) {
        ctx->lidar_target_found     = true;
        ctx->lidar_target_dist_mm   = res.best_can_dist;
        ctx->lidar_target_angle_deg = res.best_can_angle;
        ctx->lidar_target_width_mm  = res.best_can_width;
        app_post_event((app_event_t){.type = EVT_LIDAR_TARGET, .data = (int32_t)res.best_can_dist});
    } else {
        ctx->lidar_target_found     = false;
        ctx->lidar_target_dist_mm   = (res.best_any_dist <= BSP_LIDAR_MAX_DIST_MM) ? res.best_any_dist : 0;
        ctx->lidar_target_angle_deg = res.best_any_angle;
        ctx->lidar_target_width_mm  = res.best_any_width;
    }
}

/* Single 100 Hz speed-loop step for one wheel: ramp, clean zero stop, PI + feedforward. */
static float bsp_speed_wheel_step(pid_ctrl_t *pid, float *ramp, float target, float measure, float dt) {
    if (BSP_SPEED_ACCEL_MM_S2 > 0.0f) {
        float step = BSP_SPEED_ACCEL_MM_S2 * dt;
        float diff = target - *ramp;
        *ramp += (diff > step) ? step : (diff < -step) ? -step : diff;
    } else {
        *ramp = target;
    }

    if (*ramp == 0.0f) {
        PID_Reset(pid);
        return 0.0f;
    }

    return PID_Update(pid, *ramp, measure, dt);
}

#if BSP_SPEED_TEST
static float bsp_speed_test_mm_s = 0.0f;

#define BSP_X100(x)  (long)((x) * 100.0f + 0.5f) / 100, (long)((x) * 100.0f + 0.5f) % 100

static bool bsp_parse_number(const char *s, float *out) {
    float sign = 1.0f, val = 0.0f, scale = 0.0f;
    bool digit = false;
    while (*s == ' ' || *s == '\t' || *s == '=') {
        s++;
    }
    if (*s == '-' || *s == '+') {
        sign = (*s == '-') ? -1.0f : 1.0f;
        s++;
    }
    for (; *s != '\0' && *s != ' ' && *s != '\t'; s++) {
        if (*s >= '0' && *s <= '9') {
            digit = true;
            if (scale == 0.0f) {
                val = val * 10.0f + (float)(*s - '0');
            } else {
                val += (float)(*s - '0') * scale;
                scale *= 0.1f;
            }
        } else if ((*s == '.' || *s == ',') && scale == 0.0f) {
            scale = 0.1f;
        } else {
            return false;
        }
    }
    if (!digit) {
        return false;
    }
    *out = sign * val;
    return true;
}

static void bsp_speed_test_command(bsp_ctx_t *ctx, ble_command_type_t type, const char *str) {
    char up[BLE_CMD_MAX_LEN];
    size_t n = 0;
    float v = ctx->speed_loop_on ? bsp_speed_test_mm_s : 0.0f;

    while (*str == ' ' || *str == '\t') {
        str++;
    }
    for (; str[n] != '\0' && n < sizeof(up) - 1; n++) {
        up[n] = (str[n] >= 'a' && str[n] <= 'z') ? (char)(str[n] - ('a' - 'A')) : str[n];
    }
    up[n] = '\0';

    if (type == BLE_CMD_STOP) {
        bsp_speed_test_mm_s = 0.0f;
        bsp_motors_coast();
        printf("[PID] Arret : roue libre\r\n");
        return;
    }
    if (type == BLE_CMD_MANUAL_FWD || type == BLE_CMD_MANUAL_BWD) {
        v += (type == BLE_CMD_MANUAL_FWD) ? BSP_SPEED_TEST_STEP : -BSP_SPEED_TEST_STEP;
    } else if (type != BLE_CMD_CUSTOM) {
        return;
    } else if (up[0] == '?') {
        printf("[PID] KP %ld.%02ld KI %ld.%02ld KD %ld.%02ld | KFF %ld.%02ld OFFSET %ld | rampe %ld mm/s2 | max %ld | consigne %ld mm/s | boucle %s\r\n",
               BSP_X100(ctx->pid_left.kp), BSP_X100(ctx->pid_left.ki), BSP_X100(ctx->pid_left.kd),
               BSP_X100(ctx->pid_left.kff), (long)ctx->pid_left.ff_offset,
               (long)BSP_SPEED_ACCEL_MM_S2, (long)BSP_SPEED_CMD_MAX,
               (long)v, ctx->speed_loop_on ? "ON" : "OFF");
        return;
    } else if (up[0] == 'K' && (up[1] == 'P' || up[1] == 'I')) {
        float k;
        if (!bsp_parse_number(&up[2], &k) || k < 0.0f) {
            printf("[PID] Valeur invalide : %s\r\n", str);
            return;
        }
        if (up[1] == 'P') {
            ctx->pid_left.kp = k;
            ctx->pid_right.kp = k;
        } else {
            ctx->pid_left.ki = k;
            ctx->pid_right.ki = k;
        }
        printf("[PID] KP %ld.%02ld KI %ld.%02ld\r\n", BSP_X100(ctx->pid_left.kp), BSP_X100(ctx->pid_left.ki));
        return;
    } else if ((up[0] == 'K' && up[1] == 'F') || (up[0] == 'F' && up[1] == 'O')) {
        float k;
        if (!bsp_parse_number(&up[2], &k) || k < 0.0f) {
            printf("[PID] Valeur invalide : %s\r\n", str);
            return;
        }
        float kff = (up[0] == 'K') ? k : ctx->pid_left.kff;
        float off = (up[0] == 'F') ? k : ctx->pid_left.ff_offset;
        PID_SetFeedforward(&ctx->pid_left, kff, off);
        PID_SetFeedforward(&ctx->pid_right, kff, off);
        printf("[PID] KFF %ld.%02ld OFFSET %ld\r\n", BSP_X100(kff), (long)off);
        return;
    } else if (up[0] == 'V') {
        if (!bsp_parse_number(&up[1], &v)) {
            printf("[PID] Valeur invalide : %s\r\n", str);
            return;
        }
    } else {
        return;
    }

    if (v > BSP_SPEED_TEST_MAX) {
        v = BSP_SPEED_TEST_MAX;
    } else if (v < -BSP_SPEED_TEST_MAX) {
        v = -BSP_SPEED_TEST_MAX;
    }
    bsp_speed_test_mm_s = v;
    bsp_motors_set_target_speed(v, v);
    printf("[PID] Consigne %ld mm/s (KP %ld.%02ld, KI %ld.%02ld)\r\n", (long)v,
           BSP_X100(ctx->pid_left.kp), BSP_X100(ctx->pid_left.ki));
}
#endif

static void bsp_process(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    uint32_t now = HAL_GetTick();
    const float dt = (float)BSP_POLL_PERIOD_MS / 1000.0f;

    /* 1. Push button sampling and debouncing (USER_BTN on PC13) */
    bool user_pressed = (HAL_GPIO_ReadPin(USER_BTN_GPIO_Port, USER_BTN_Pin) == GPIO_PIN_RESET);
    if (debounce_process(&ctx->deb_user_btn, user_pressed, now)) {
        printf("[BTN] USER_BTN (PC13) Clicked! Posting EVT_BTN_USER_CLICK\r\n");
        app_post_event((app_event_t){.type = EVT_BTN_USER_CLICK, .data = 0});
    }

    bool pwr_pressed = (HAL_GPIO_ReadPin(PWR_BUTTON_GPIO_Port, PWR_BUTTON_Pin) == GPIO_PIN_RESET);
    if (debounce_process(&ctx->deb_pwr_btn, pwr_pressed, now)) {
        app_post_event((app_event_t){.type = EVT_BTN_PWR_CLICK, .data = 0});
    }

    /* 2. High-rate 100 Hz updates: Encoders, IMU, 2D Odometry, Buzzer, LiDAR */
    if (ctx->encoders_ok) {
        Encoder_Update(&ctx->enc_left, dt);
        Encoder_Update(&ctx->enc_right, dt);
    }

    if (ctx->imu_ok) {
        MPU6050_Update(&ctx->imu, dt);
    }

    if (ctx->encoders_ok) {
        float cur_l = Encoder_GetDistance(&ctx->enc_left);
        float cur_r = Encoder_GetDistance(&ctx->enc_right);
        float dl = cur_l - ctx->prev_enc_left_mm;
        float dr = cur_r - ctx->prev_enc_right_mm;
        ctx->prev_enc_left_mm = cur_l;
        ctx->prev_enc_right_mm = cur_r;

        float d_center = 0.5f * (dl + dr);
        float d_heading_deg;
        if (ctx->imu_ok) {
            float cur_imu_deg = -ctx->imu.yaw;
            d_heading_deg = cur_imu_deg - ctx->prev_imu_yaw_deg;
            ctx->prev_imu_yaw_deg = cur_imu_deg;
        } else {
            d_heading_deg = ((dl - dr) / BSP_WHEELBASE_MM) * 57.2957795f;
        }

        float mid_rad = (ctx->pose_heading_deg + 0.5f * d_heading_deg) * 0.01745329f;
        ctx->pose_x_mm += d_center * cosf(mid_rad);
        ctx->pose_y_mm += d_center * sinf(mid_rad);
        ctx->pose_heading_deg = bsp_wrap_deg(ctx->pose_heading_deg + d_heading_deg);
    }

    /* 2b. 100 Hz PI wheel speed loop: encoder speed -> PI -> DRV8833 PWM */
    if (ctx->speed_loop_on && ctx->motors_ok && ctx->encoders_ok) {
        float cmd_l = bsp_speed_wheel_step(&ctx->pid_left,  &ctx->ramp_left_mm_s,
                                           ctx->target_left_mm_s,  ctx->enc_left.speed_mm_s,  dt);
        float cmd_r = bsp_speed_wheel_step(&ctx->pid_right, &ctx->ramp_right_mm_s,
                                           ctx->target_right_mm_s, ctx->enc_right.speed_mm_s, dt);

        taskENTER_CRITICAL();
        if (ctx->speed_loop_on) {
            DRV8833_SetSpeed(&ctx->motor_left,  (int16_t)cmd_l);
            DRV8833_SetSpeed(&ctx->motor_right, (int16_t)cmd_r);
        }
        taskEXIT_CRITICAL();

#if BSP_SPEED_LOG
        static uint8_t log_div = 0;
        if (++log_div >= 5) {
            log_div = 0;
            printf("SPD,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
                   (long)ctx->target_left_mm_s,  (long)ctx->enc_left.speed_mm_s,  (long)cmd_l,
                   (long)ctx->target_right_mm_s, (long)ctx->enc_right.speed_mm_s, (long)cmd_r);
        }
#endif
    }

    if (ctx->buzzer_ok) {
        BUZZER_Process(&ctx->buzzer, now);
    }

    if (ctx->lidar_ok) {
        YDLIDAR_X2_Process(&ctx->lidar);
    }

    /* 3. Inbound BLE & VCP command parsers */
    if (ctx->ble_ok && BLE_HasCommand(&ctx->ble)) {
        char cmd_str[BLE_CMD_MAX_LEN] = {0};
        ble_command_type_t cmd_type = BLE_GetCommand(&ctx->ble, cmd_str, sizeof(cmd_str));
#if BSP_SPEED_TEST
        bsp_speed_test_command(ctx, cmd_type, cmd_str);
#endif
        app_post_event((app_event_t){.type = EVT_BLE_CMD, .data = (int32_t)cmd_type});
    }
#if (BMO_DEBUG_ENABLE != 0)
    if (ctx->vcp_cmd_ok && BLE_HasCommand(&ctx->vcp_cmd)) {
        char cmd_str[BLE_CMD_MAX_LEN] = {0};
        ble_command_type_t cmd_type = BLE_GetCommand(&ctx->vcp_cmd, cmd_str, sizeof(cmd_str));
        printf("[VCP] Command: '%s'\r\n", cmd_str);
#if BSP_SPEED_TEST
        bsp_speed_test_command(ctx, cmd_type, cmd_str);
#endif
        app_post_event((app_event_t){.type = EVT_BLE_CMD, .data = (int32_t)cmd_type});
    }
#endif

    /* 4. Heartbeat LED (500 ms) */
    if ((int32_t)(now - ctx->last_heartbeat_ms) >= BSP_HEARTBEAT_PERIOD_MS) {
        ctx->last_heartbeat_ms = now;
        HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);
    }

    /* 5a. LiDAR 360-deg Angular Clustering (Can vs Wall discrimination, every 200 ms) */
    static uint32_t last_lidar_scan_ms = 0;
    if (ctx->lidar_ok && ctx->lidar_motor_on && (int32_t)(now - last_lidar_scan_ms) >= 200) {
        last_lidar_scan_ms = now;
        bsp_lidar_cluster_scan(ctx);
    }

    /* 5b. ToF Distance Sensors (100 ms)
     * - Center ToF (PB13 -> 0x32): Dedicated Can / Gripper sensor inside the jaw.
     * - Left ToF (PC2 -> 0x30) & Right ToF (PC3 -> 0x31): Downward-facing Cliff sensors.
     */
    if ((int32_t)(now - ctx->last_tof_ms) >= BSP_TOF_PERIOD_MS) {
        ctx->last_tof_ms = now;

        if (ctx->tof_left_ok) {
            ctx->tof_left_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_left, NULL);
        }
        if (ctx->tof_right_ok) {
            ctx->tof_right_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_right, NULL);
        }
        if (ctx->tof_center_ok) {
            ctx->tof_center_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_center, NULL);
        }

        /* 1. Can / Gripper close-range detection (< BSP_TOF_GRIPPER_MM) */
        uint16_t can_dist_mm = ctx->tof_center_ok ? ctx->tof_center_mm : ctx->tof_left_mm;
        if ((ctx->tof_center_ok || ctx->tof_left_ok) && can_dist_mm > 0 && can_dist_mm < BSP_TOF_GRIPPER_MM) {
            app_post_event((app_event_t){.type = EVT_TOF_OBJECT, .data = (int32_t)can_dist_mm});
        }

#if (BSP_TOF_CLIFF_ENABLE != 0)
        /* 2. Cliff / Table edge safety brake (floor distance > BSP_TOF_CLIFF_MM) */
        if (ctx->tof_left_ok && ctx->tof_left_mm > BSP_TOF_CLIFF_MM && ctx->tof_left_mm < 60000) {
            bsp_motors_brake();
        }
        if (ctx->tof_right_ok && ctx->tof_right_mm > BSP_TOF_CLIFF_MM && ctx->tof_right_mm < 60000) {
            bsp_motors_brake();
        }
#endif
    }

    /* 6. APDS-9960 Color sensor read (every 150 ms) */
    if (ctx->color_ok && (int32_t)(now - ctx->last_color_ms) >= 150) {
        ctx->last_color_ms = now;
        if (APDS9960_ReadData(&ctx->color, &ctx->color_data)) {
            bmo_can_color_t color = APDS9960_ClassifyColor(&ctx->color_data);
            ctx->detected_color = color;

            if (color == BMO_CAN_COLOR_RED ||
                color == BMO_CAN_COLOR_GREEN ||
                color == BMO_CAN_COLOR_BLUE) {
                /* Decoupled Active Object: post periodic color event; FSM consumes it in VERIFY_COLOR */
                app_post_event((app_event_t){.type = EVT_CAN_COLOR, .data = (int32_t)color});
            }
        }
    }

    /* 7. Battery & Charger monitoring (BQ27220 & BQ25896 every 1000 ms) */
    if ((int32_t)(now - ctx->last_power_ms) >= BSP_POWER_PERIOD_MS) {
        ctx->last_power_ms = now;

        if (ctx->fuel_gauge_ok) {
            (void)BQ27220_Update(&ctx->fuel_gauge);
            if (ctx->fuel_gauge.terminate_discharge || ctx->fuel_gauge.sys_down) {
                app_post_event((app_event_t){
                    .type = EVT_BATTERY_LOW,
                    .data = (int32_t)ctx->fuel_gauge.voltage_mv
                });
            }
        }
        if (ctx->charger_ok) {
            (void)BQ25896_Update(&ctx->charger);
            /* Auto re-arm 5V Boost if USB was unplugged after boot (OTG needs a 0->1 transition) */
            if (ctx->boost_desired && ctx->charger.vbus_status == BQ_VBUS_NONE) {
                (void)BQ25896_SetBoostMode(&ctx->charger, false);
                (void)BQ25896_SetBoostMode(&ctx->charger, true);
                printf("[BSP] USB absent & 5V Boost OFF -> Auto re-arming 5V Boost (OTG)\r\n");
            }
        }
    }

    /* 8. Refresh BQ25896 I2C watchdog timer (every 10 s to avoid WD timeout) */
    if (ctx->charger_ok && (int32_t)(now - ctx->last_wd_reset_ms) >= BSP_WD_RESET_PERIOD_MS) {
        ctx->last_wd_reset_ms = now;
        (void)BQ25896_ResetWatchdog(&ctx->charger);
    }
}

/* HSV to RGB color space conversion (h: 0..359, s/v: 0..255) */
static void hsv_to_rgb(int h, int s, int v, uint8_t *r, uint8_t *g, uint8_t *b) {
    h = ((h % 360) + 360) % 360;
    if (s <= 0) {
        *r = *g = *b = (uint8_t)v;
        return;
    }

    int region = h / 60;
    int rem = h % 60;
    int p = (v * (255 - s)) / 255;
    int q = (v * (255 - (s * rem) / 60)) / 255;
    int t = (v * (255 - (s * (60 - rem)) / 60)) / 255;

    switch (region) {
    case 0: *r = (uint8_t)v; *g = (uint8_t)t; *b = (uint8_t)p; break;
    case 1: *r = (uint8_t)q; *g = (uint8_t)v; *b = (uint8_t)p; break;
    case 2: *r = (uint8_t)p; *g = (uint8_t)v; *b = (uint8_t)t; break;
    case 3: *r = (uint8_t)p; *g = (uint8_t)q; *b = (uint8_t)v; break;
    case 4: *r = (uint8_t)t; *g = (uint8_t)p; *b = (uint8_t)v; break;
    default: *r = (uint8_t)v; *g = (uint8_t)p; *b = (uint8_t)q; break;
    }
}

uint32_t bsp_get_tick_ms(void) {
    return HAL_GetTick();
}

void bsp_status_led_set(bool on) {
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bsp_status_led_toggle(void) {
    HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);
}

void bsp_neopixel_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    np_led_set_all_RGB(r, g, b);
    np_led_render();
}

void bsp_neopixel_set_hsv(int hue, int sat, int val) {
    uint8_t r, g, b;
    hsv_to_rgb(hue, sat, val, &r, &g, &b);
    np_led_set_all_RGB(r, g, b);
    np_led_render();
}

void bsp_neopixel_clear(void) {
    np_led_clear();
}

void bsp_leds_process(void) {
    static uint8_t state = 0;

    HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);

    switch (state) {
    case 0: /* RED */
        np_led_set_all_RGB(30, 0, 0);
        np_led_render();
        state = 1;
        break;
    case 1: /* GREEN */
        np_led_set_all_RGB(0, 30, 0);
        np_led_render();
        state = 2;
        break;
    case 2: /* BLUE */
        np_led_set_all_RGB(0, 0, 30);
        np_led_render();
        state = 3;
        break;
    case 3: /* WHITE */
        np_led_set_all_RGB(25, 25, 25);
        np_led_render();
        state = 4;
        break;
    case 4: /* YELLOW */
        np_led_set_all_RGB(30, 20, 0);
        np_led_render();
        state = 5;
        break;
    case 5: /* PURPLE */
        np_led_set_all_RGB(30, 0, 30);
        np_led_render();
        state = 6;
        break;
    case 6: /* CYAN */
        np_led_set_all_RGB(0, 30, 30);
        np_led_render();
        state = 7;
        break;
    case 7: /* OFF */
        np_led_clear();
        state = 0;
        break;
    default:
        state = 0;
        break;
    }
}

void bsp_oled_clear(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->display_present) {
        return;
    }
    ssd1306_Fill(Black);
}

void bsp_oled_fill_rect(int x, int y, int w, int h, bool on) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->display_present || w <= 0 || h <= 0) {
        return;
    }

    int x1 = x < 0 ? 0 : x;
    int y1 = y < 0 ? 0 : y;
    int x2 = x + w - 1;
    int y2 = y + h - 1;
    if (x2 >= BSP_OLED_WIDTH) {
        x2 = BSP_OLED_WIDTH - 1;
    }
    if (y2 >= BSP_OLED_HEIGHT) {
        y2 = BSP_OLED_HEIGHT - 1;
    }
    if (x1 > x2 || y1 > y2) {
        return;
    }

    ssd1306_FillRectangle((uint8_t)x1, (uint8_t)y1, (uint8_t)x2, (uint8_t)y2, on ? White : Black);
}

void bsp_oled_draw_string(int x, int y, const char *str, bool on) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->display_present) {
        return;
    }
    if (x < 0 || y < 0 || x >= BSP_OLED_WIDTH || y >= BSP_OLED_HEIGHT) {
        return;
    }

    char buf[32];
    size_t n = strlen(str);
    if (n >= sizeof(buf)) {
        n = sizeof(buf) - 1;
    }
    memcpy(buf, str, n);
    buf[n] = '\0';

    ssd1306_SetCursor((uint8_t)x, (uint8_t)y);
    ssd1306_WriteString(buf, *OLED_FONT, on ? White : Black);
}

/* Ne fait plus le transfert : demande un rafraichissement a la tache
 * d'affichage et revient tout de suite (run-to-completion de l'app). */
void bsp_oled_show(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->display_request != NULL) {
        xSemaphoreGive(ctx->display_request);
    }
}

void bsp_motors_set_speed(int16_t left_permille, int16_t right_permille) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->motors_ok) {
        return;
    }
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (running) {
        taskENTER_CRITICAL();
    }
    ctx->speed_loop_on = false;
    DRV8833_SetSpeed(&ctx->motor_left, left_permille);
    DRV8833_SetSpeed(&ctx->motor_right, right_permille);
    if (running) {
        taskEXIT_CRITICAL();
    }
}

void bsp_motors_set_target_speed(float left_mm_s, float right_mm_s) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->motors_ok || !ctx->encoders_ok) {
        return;
    }
    if (!isfinite(left_mm_s) || !isfinite(right_mm_s)) {
        return;
    }
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (running) {
        taskENTER_CRITICAL();
    }
    if (!ctx->speed_loop_on) {
        ctx->ramp_left_mm_s  = ctx->enc_left.speed_mm_s;
        ctx->ramp_right_mm_s = ctx->enc_right.speed_mm_s;
        PID_Preset(&ctx->pid_left,  (float)ctx->motor_left.current_speed,  ctx->ramp_left_mm_s);
        PID_Preset(&ctx->pid_right, (float)ctx->motor_right.current_speed, ctx->ramp_right_mm_s);
    }
    ctx->target_left_mm_s  = left_mm_s;
    ctx->target_right_mm_s = right_mm_s;
    ctx->speed_loop_on = true;
    if (running) {
        taskEXIT_CRITICAL();
    }
}

void bsp_motors_brake(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->motors_ok) {
        return;
    }
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (running) {
        taskENTER_CRITICAL();
    }
    ctx->speed_loop_on = false;
    DRV8833_Brake(&ctx->motor_left);
    DRV8833_Brake(&ctx->motor_right);
    if (running) {
        taskEXIT_CRITICAL();
    }
}

void bsp_motors_coast(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->motors_ok) {
        return;
    }
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (running) {
        taskENTER_CRITICAL();
    }
    ctx->speed_loop_on = false;
    DRV8833_Coast(&ctx->motor_left);
    DRV8833_Coast(&ctx->motor_right);
    if (running) {
        taskEXIT_CRITICAL();
    }
}

void bsp_motors_set_sleep(bool sleep) {
    if (sleep) {
        bsp_motors_coast();
        HAL_GPIO_WritePin(MOT_nSLEEP_GPIO_Port, MOT_nSLEEP_Pin, GPIO_PIN_RESET);
    } else {
        HAL_GPIO_WritePin(MOT_nSLEEP_GPIO_Port, MOT_nSLEEP_Pin, GPIO_PIN_SET);
    }
}

void bsp_lidar_set_motor(bool enable) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->lidar_motor_on = enable;
    if (htim16.Instance != NULL) {
        __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, enable ? 65 : 0);
    }
    if (!enable) {
        ctx->lidar_target_found = false;
        ctx->lidar_target_dist_mm = 0;
        ctx->lidar_target_width_mm = 0;
    }
}

void bsp_gripper_grab(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->gripper_ok) {
        SERVO_Grip(&ctx->gripper);
    }
}

void bsp_gripper_release(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->gripper_ok) {
        SERVO_Release(&ctx->gripper);
    }
}

void bsp_gripper_set_angle(uint16_t angle_deg) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->gripper_ok) {
        SERVO_SetAngle(&ctx->gripper, angle_deg);
    }
}

void bsp_buzzer_play(uint8_t sound_id) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->buzzer_ok && sound_id <= (uint8_t)BMO_SOUND_MATCH_START) {
        BUZZER_PlaySound(&ctx->buzzer, (bmo_sound_t)sound_id);
    }
}

void bsp_buzzer_stop(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->buzzer_ok) {
        BUZZER_Stop(&ctx->buzzer);
    }
}

void bsp_get_tof_distances(uint16_t *left_mm, uint16_t *right_mm) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (left_mm != NULL) {
        *left_mm = ctx->tof_left_mm;
    }
    if (right_mm != NULL) {
        *right_mm = ctx->tof_right_mm;
    }
}

uint16_t bsp_get_tof_center_mm(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->tof_center_ok ? ctx->tof_center_mm : ctx->tof_left_mm;
}

bool bsp_get_lidar_target(uint16_t *dist_mm, int16_t *angle_deg) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (dist_mm != NULL) {
        *dist_mm = ctx->lidar_target_dist_mm;
    }
    if (angle_deg != NULL) {
        *angle_deg = ctx->lidar_target_angle_deg;
    }
    return ctx->lidar_target_found;
}

uint16_t bsp_get_lidar_target_width(void) {
    return bsp_ctx.lidar_target_width_mm;
}

const uint16_t* bsp_get_lidar_distances(float *scan_hz) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (scan_hz != NULL) {
        *scan_hz = ctx->lidar.scan_frequency_hz;
    }
    return ctx->lidar.distances;
}

uint8_t bsp_get_detected_color(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return (uint8_t)ctx->detected_color;
}

const char* bsp_get_color_name(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return APDS9960_ColorToString(ctx->detected_color);
}

void bsp_get_color_raw(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c, uint8_t *prox) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (r != NULL) *r = ctx->color_data.red;
    if (g != NULL) *g = ctx->color_data.green;
    if (b != NULL) *b = ctx->color_data.blue;
    if (c != NULL) *c = ctx->color_data.clear;
    if (prox != NULL) *prox = ctx->color_data.proximity;
}

float bsp_get_imu_yaw(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->imu_ok ? ctx->imu.yaw : 0.0f;
}

uint16_t bsp_get_battery_mv(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->fuel_gauge_ok && ctx->fuel_gauge.voltage_mv > 0) {
        return ctx->fuel_gauge.voltage_mv;
    }
    if (ctx->charger_ok) {
        return ctx->charger.vbat_mv;
    }
    return 0;
}

uint8_t bsp_get_battery_soc(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->fuel_gauge_ok ? (uint8_t)ctx->fuel_gauge.soc_percent : 0;
}

void bsp_power_set_boost(bool enable) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->boost_desired = enable;
    if (ctx->charger_ok) {
        (void)BQ25896_SetBoostMode(&ctx->charger, enable);
    }
}

bool bsp_power_is_usb_connected(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->charger_ok) {
        return false;
    }
    return (ctx->charger.vbus_status == BQ_VBUS_USB_SDP) ||
           (ctx->charger.vbus_status == BQ_VBUS_ADAPTER) ||
           (ctx->charger.vbus_status != BQ_VBUS_OTG && ctx->charger.vbus_mv >= 3800);
}

uint8_t bsp_power_get_charge_status(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->charger_ok ? (uint8_t)ctx->charger.charge_status : 0;
}

uint16_t bsp_power_get_charge_ma(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->charger_ok ? ctx->charger.ichg_ma : 0;
}

void bsp_power_enter_ship_mode(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->boost_desired = false;
    if (ctx->charger_ok) {
        (void)BQ25896_SetBoostMode(&ctx->charger, false);
        (void)BQ25896_EnterShipMode(&ctx->charger);
    }
}

void bsp_ble_send(const char *msg) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->ble_ok && msg != NULL) {
        BLE_SendString(&ctx->ble, msg);
    }
}

void bsp_pose_reset_and_calibrate(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    lidar_scan_res_t res = {0};
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);

    if (running && ctx->lidar_ok) {
        bsp_lidar_scan_clusters(ctx, &res);
    }

    bool y_walls = (res.wall_left_mm >= 150 && res.wall_left_mm <= 1500 &&
                    res.wall_right_mm >= 150 && res.wall_right_mm <= 1500 &&
                    (res.wall_left_mm + res.wall_right_mm) >= 500);
    bool x_walls = (res.wall_front_mm >= 150 && res.wall_front_mm <= 2000 &&
                    res.wall_back_mm >= 150 && res.wall_back_mm <= 2000 &&
                    (res.wall_front_mm + res.wall_back_mm) >= 600);

    if (running) {
        taskENTER_CRITICAL();
    }

    if (ctx->encoders_ok) {
        Encoder_Reset(&ctx->enc_left);
        Encoder_Reset(&ctx->enc_right);
    }
    ctx->prev_enc_left_mm  = 0.0f;
    ctx->prev_enc_right_mm = 0.0f;
    ctx->prev_imu_yaw_deg  = ctx->imu_ok ? -ctx->imu.yaw : 0.0f;
    ctx->pose_heading_deg  = 0.0f;
    ctx->pose_x_mm         = 0.0f;
    ctx->pose_y_mm         = 0.0f;

    ctx->table_x_min_mm    = -0.5f * (float)BSP_TABLE_LENGTH_MM;
    ctx->table_x_max_mm    =  0.5f * (float)BSP_TABLE_LENGTH_MM;
    ctx->table_y_min_mm    = -0.5f * (float)BSP_TABLE_WIDTH_MM;
    ctx->table_y_max_mm    =  0.5f * (float)BSP_TABLE_WIDTH_MM;
    ctx->zone_red_x_mm     = (float)BSP_ZONE_RED_X_MM;
    ctx->zone_red_y_mm     = (float)BSP_ZONE_RED_Y_MM;
    ctx->zone_green_x_mm   = (float)BSP_ZONE_GREEN_X_MM;
    ctx->zone_green_y_mm   = (float)BSP_ZONE_GREEN_Y_MM;
    ctx->ignored_can_count = 0;

    if (y_walls) {
        float half_w = 0.5f * ((float)res.wall_left_mm + (float)res.wall_right_mm);
        ctx->pose_y_mm       = (float)res.wall_left_mm - half_w;
        ctx->table_y_min_mm  = -half_w;
        ctx->table_y_max_mm  =  half_w;
        ctx->zone_red_y_mm   = -half_w + 120.0f;
        ctx->zone_green_y_mm =  half_w - 120.0f;
    }

    if (x_walls) {
        float half_l = 0.5f * ((float)res.wall_front_mm + (float)res.wall_back_mm);
        ctx->pose_x_mm       = (float)res.wall_back_mm - half_l;
        ctx->table_x_min_mm  = -half_l;
        ctx->table_x_max_mm  =  half_l;
    }

    float px = ctx->pose_x_mm;
    float py = ctx->pose_y_mm;

    if (running) {
        taskEXIT_CRITICAL();
        if (x_walls || y_walls) {
            printf("[POSE] Walls detected by LiDAR (L:%u R:%u F:%u B:%u) -> Auto-localized at (%.0f, %.0f) mm\r\n",
                   res.wall_left_mm, res.wall_right_mm, res.wall_front_mm, res.wall_back_mm,
                   px, py);
        } else {
            printf("[POSE] No walls seen -> Using default origin (0, 0) mm\r\n");
        }
    }
}

void bsp_get_pose(float *x_mm, float *y_mm, float *heading_deg) {
    bsp_ctx_t *ctx = &bsp_ctx;
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    if (running) {
        taskENTER_CRITICAL();
    }
    if (x_mm != NULL)        *x_mm = ctx->pose_x_mm;
    if (y_mm != NULL)        *y_mm = ctx->pose_y_mm;
    if (heading_deg != NULL) *heading_deg = ctx->pose_heading_deg;
    if (running) {
        taskEXIT_CRITICAL();
    }
}

void bsp_get_zone_coords(uint8_t color_id, float *zone_x_mm, float *zone_y_mm) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (color_id == 1) { /* Red can -> Red zone (-Y Left) */
        if (zone_x_mm != NULL) *zone_x_mm = ctx->zone_red_x_mm;
        if (zone_y_mm != NULL) *zone_y_mm = ctx->zone_red_y_mm;
    } else {             /* Green or fallback -> Green zone (+Y Right) */
        if (zone_x_mm != NULL) *zone_x_mm = ctx->zone_green_x_mm;
        if (zone_y_mm != NULL) *zone_y_mm = ctx->zone_green_y_mm;
    }
}

void bsp_ignore_can_in_front(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    float can_x = 0.0f;
    float can_y = 0.0f;
    uint8_t total = 0;

    if (running) {
        taskENTER_CRITICAL();
    }

    float rad = ctx->pose_heading_deg * 0.01745329f;
    can_x = ctx->pose_x_mm + BSP_CAN_IN_FRONT_DIST_MM * cosf(rad);
    can_y = ctx->pose_y_mm + BSP_CAN_IN_FRONT_DIST_MM * sinf(rad);

    bool updated = false;
    for (uint8_t i = 0; i < ctx->ignored_can_count; i++) {
        if (hypotf(can_x - ctx->ignored_can_x_mm[i],
                   can_y - ctx->ignored_can_y_mm[i]) <= (float)BSP_IGNORED_CAN_RADIUS_MM) {
            ctx->ignored_can_x_mm[i] = can_x;
            ctx->ignored_can_y_mm[i] = can_y;
            updated = true;
            break;
        }
    }
    if (!updated && ctx->ignored_can_count < BSP_MAX_IGNORED_CANS) {
        ctx->ignored_can_x_mm[ctx->ignored_can_count] = can_x;
        ctx->ignored_can_y_mm[ctx->ignored_can_count] = can_y;
        ctx->ignored_can_count++;
    }
    total = ctx->ignored_can_count;

    if (running) {
        taskEXIT_CRITICAL();
    }

    printf("[POSE] Ignored can saved at (%.0f, %.0f) mm (total ignored: %u)\r\n",
           can_x, can_y, total);
}

uint8_t bsp_get_ignored_can_count(void) {
    return bsp_ctx.ignored_can_count;
}

float bsp_get_encoders_avg_dist_mm(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (!ctx->encoders_ok) {
        return 0.0f;
    }
    return 0.5f * (Encoder_GetDistance(&ctx->enc_left) + Encoder_GetDistance(&ctx->enc_right));
}

void bsp_drive_heading(int16_t forward_mm_s, float heading_error_deg) {
    if (forward_mm_s == 0) {
        if (fabsf(heading_error_deg) <= 4.0f) {
            bsp_motors_brake();
            return;
        }
        float turn_mm_s = heading_error_deg * 2.5f;
        if (turn_mm_s > 0.0f) {
            if (turn_mm_s < 55.0f)       turn_mm_s = 55.0f;
            else if (turn_mm_s > 120.0f) turn_mm_s = 120.0f;
        } else {
            if (turn_mm_s > -55.0f)       turn_mm_s = -55.0f;
            else if (turn_mm_s < -120.0f) turn_mm_s = -120.0f;
        }
        bsp_motors_set_target_speed(turn_mm_s, -turn_mm_s);
        return;
    }

    float turn_mm_s = heading_error_deg * 2.0f;
    if (turn_mm_s > 100.0f) {
        turn_mm_s = 100.0f;
    } else if (turn_mm_s < -100.0f) {
        turn_mm_s = -100.0f;
    }

    float v_left  = (float)forward_mm_s + turn_mm_s;
    float v_right = (float)forward_mm_s - turn_mm_s;
    if (v_left > 220.0f)       v_left = 220.0f;
    else if (v_left < -220.0f) v_left = -220.0f;
    if (v_right > 220.0f)       v_right = 220.0f;
    else if (v_right < -220.0f) v_right = -220.0f;

    bsp_motors_set_target_speed(v_left, v_right);
}

/**
  * @brief  Route UART RX complete events to peripheral drivers.
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (huart->Instance == USART3) {
        if (ctx->ble_ok) {
            BLE_RxCallback(&ctx->ble);
        }
    }
#if (BMO_DEBUG_ENABLE != 0)
    else if (huart->Instance == USART2) {
        if (ctx->vcp_cmd_ok) {
            BLE_RxCallback(&ctx->vcp_cmd);
        }
    }
#endif
}

/**
  * @brief  Recover interrupt-driven UART RX (USART3 BLE / USART2 VCP) after ORE/FE/NE error.
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (huart->Instance == USART3) {
        if (ctx->ble_ok) {
            BLE_ErrorCallback(&ctx->ble);
        }
    }
#if (BMO_DEBUG_ENABLE != 0)
    else if (huart->Instance == USART2) {
        if (ctx->vcp_cmd_ok) {
            BLE_ErrorCallback(&ctx->vcp_cmd);
        }
    }
#endif
}

/*
 * Optional EXTI Interrupt ISR Handler (Template for future optimization)
 * Activates when EXTI interrupts are unmasked in CubeMX NVIC.
 *
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    switch (GPIO_Pin) {
        case MOT_nFAULT_Pin:
            // Fast shutdown: brake motors immediately
            bsp_ctx.speed_loop_on = false;
            DRV8833_Brake(&bsp_ctx.motor_left);
            DRV8833_Brake(&bsp_ctx.motor_right);
            break;
        case CHARGER_INT_Pin:
            // Charger status/fault change
            break;
        case COLOR_INT_Pin:
            // Can optical proximity detection
            break;
        default:
            break;
    }
}
*/
