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

#define BSP_TASK_STACK_DEPTH    512     /* in 32-bit words */
#define BSP_POLL_PERIOD_MS      10      /* real-time 10 ms period (100 Hz) */
#define BSP_DISPLAY_STACK_DEPTH 256     /* in 32-bit words */

#define BSP_HEARTBEAT_PERIOD_MS 500
#define BSP_TOF_PERIOD_MS       100
#define BSP_COLOR_PERIOD_MS     100     /* 10 Hz APDS-9960 polling (matches ToF_C for close-range fusion) */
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
    vl53l0x_t         tof_center;       /* Dedicated Center Can / Gripper ToF (XSHUT_TOF_C / PB13 -> 0x32) */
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
    float             dynamic_zone_radius_mm;
    float             dynamic_table_margin_mm;
    float             ignored_can_x_mm[BSP_MAX_IGNORED_CANS];
    float             ignored_can_y_mm[BSP_MAX_IGNORED_CANS];
    uint8_t           ignored_can_count;

    /* Subsampling timestamp counters */
    uint32_t          last_heartbeat_ms;
    uint32_t          last_tof_ms;
    uint32_t          last_color_ms;
    uint32_t          last_power_ms;
    uint32_t          last_wd_reset_ms;
    uint32_t          last_np_ms;

    /* NeoPixel animation state */
    bsp_neopixel_anim_t np_anim;
    uint8_t           np_base_r;
    uint8_t           np_base_g;
    uint8_t           np_base_b;
    uint32_t          np_anim_start_ms;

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
    uint8_t           lidar_pwm_cur;
    bool              boost_desired;
    bool              walls_calibrated;
    bool              buzzer_enabled;
} bsp_ctx_t;

static bsp_ctx_t bsp_ctx;

static void bsp_task(void *unused);
static void bsp_process(void);
static void bsp_display_task(void *unused);
static void bsp_neopixel_render_frame(bsp_ctx_t *ctx, uint32_t now_ms);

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
        HAL_Delay(5);
        (void)BQ25896_SetBoostMode(&ctx->charger, true);
        HAL_Delay(50);
        (void)BQ25896_Update(&ctx->charger);
        ctx->charger_ok = true;
        const char *rail_5v = bsp_power_is_usb_connected()
                              ? "USB (Boost armed)"
                              : (ctx->charger.vbus_status == BQ_VBUS_OTG ? "Boost OTG ON" : "Boost OFF!");
        printf("[BSP] BQ25896 Charger (I2C1 0x%02X): OK (VBUS: %u mV, VBAT: %u mV, 5V: %s, ST:%u FLT:0x%02X)\r\n",
               ctx->charger.i2c_addr >> 1,
               ctx->charger.vbus_mv,
               ctx->charger.vbat_mv,
               rail_5v,
               (unsigned)ctx->charger.vbus_status,
               (unsigned)(ctx->charger.fault_latched | ctx->charger.fault_current));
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
#if (BSP_NEOPIXEL_ENABLE != 0)
    printf("[BSP] NeoPixel (TIM15 CH1 / PB14): OK (%u%%)\r\n", (unsigned)BSP_NEOPIXEL_BRIGHTNESS_PCT);
    bsp_neopixel_set_anim(BSP_NP_BOOT_RAINBOW, 0, 0, 0);
#else
    printf("[BSP] NeoPixel (TIM15 CH1 / PB14): OFF (BSP_NEOPIXEL_ENABLE=0)\r\n");
#endif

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
        ctx->buzzer_enabled = (BSP_BUZZER_ENABLE != 0);
        if (ctx->buzzer_enabled) {
            printf("[BSP] Buzzer (TIM17 CH1 / PB5): OK\r\n");
            BUZZER_PlaySound(&ctx->buzzer, BMO_SOUND_BOOT);
        } else {
            printf("[BSP] Buzzer (TIM17 CH1 / PB5): MUTED (send BUZZ to enable)\r\n");
        }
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
            int32_t gz_c = (int32_t)lroundf(ctx->imu.gyro_z_offset * 100.0f);
            const char *gz_sign = (gz_c < 0) ? "-" : "";
            int32_t gz_abs = (gz_c < 0) ? -gz_c : gz_c;
            printf("[BSP] MPU-6050 IMU: Calibrated (Gyro Z offset = %s%ld.%02ld deg/s)\r\n",
                   gz_sign, (long)(gz_abs / 100), (long)(gz_abs % 100));
        }
    } else {
        printf("[BSP] MPU-6050 IMU (I2C1/I2C3): Not detected (using encoder odometry)\r\n");
    }

    /* VL53L0X ToF Sensors Architecture:
     * - Left Cliff ToF (PC2 / XSHUT_TOF_L -> 0x30): Floor sensor pointing down on front-left.
     * - Right Cliff ToF (PC3 / XSHUT_TOF_R -> 0x31): Floor sensor pointing down on front-right.
     * - Center ToF (PB13 / XSHUT_TOF_C -> 0x32): Dedicated Can / Gripper sensor inside jaw.
     */
    ctx->tof_left_mm   = 65535;
    ctx->tof_right_mm  = 65535;
    ctx->tof_center_mm = 65535;
    HAL_GPIO_WritePin(XSHUT_TOF_L_GPIO_Port, XSHUT_TOF_L_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XSHUT_TOF_R_GPIO_Port, XSHUT_TOF_R_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(XSHUT_TOF_C_GPIO_Port, XSHUT_TOF_C_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);

    ctx->tof_left_ok = bsp_init_tof(&ctx->tof_left, XSHUT_TOF_L_GPIO_Port, XSHUT_TOF_L_Pin,
                                    VL53L0X_ADDR_LEFT_8BIT, "Left Cliff (PC2)");
    ctx->tof_right_ok = bsp_init_tof(&ctx->tof_right, XSHUT_TOF_R_GPIO_Port, XSHUT_TOF_R_Pin,
                                     VL53L0X_ADDR_RIGHT_8BIT, "Right Cliff (PC3)");
    ctx->tof_center_ok = bsp_init_tof(&ctx->tof_center, XSHUT_TOF_C_GPIO_Port, XSHUT_TOF_C_Pin,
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
 * - INT_TOF_C    (PB12 / EXTI15_10) : Center ToF distance measurement complete
 * - INT_TOF_R    (PC14 / EXTI15_10) : Right ToF distance measurement complete
 * - (CHARGER_INT PC12 n'est plus sur EXTI12, partage avec PB12 ; chargeur lu par polling I2C 1 Hz)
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
} lidar_scan_res_t;

static void bsp_eval_cluster(const bsp_ctx_t *ctx, uint16_t start_deg,
                             uint16_t first_step, uint16_t last_step,
                             uint16_t min_d, uint16_t hit_count, lidar_scan_res_t *res) {
    if (hit_count < 2 || min_d < BSP_LIDAR_MIN_DIST_MM || min_d > BSP_LIDAR_MAX_DIST_MM) {
        return;
    }

    uint16_t span_deg   = (last_step - first_step) + 1;
    uint16_t width_mm   = (uint16_t)((float)min_d * (float)span_deg * 0.01745329f + 0.5f);
    uint16_t center_u16 = (uint16_t)((start_deg + (first_step + last_step) / 2) % 360);
    int16_t  center_deg = (center_u16 > 180) ? ((int16_t)center_u16 - 360) : (int16_t)center_u16;
    int16_t  abs_deg    = (center_deg < 0) ? -center_deg : center_deg;

    if (abs_deg > BSP_LIDAR_SCAN_HALF_DEG) {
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
                                  can_y - ctx->zone_red_y_mm) <= ctx->dynamic_zone_radius_mm;
        bool in_green_zone = hypotf(can_x - ctx->zone_green_x_mm,
                                    can_y - ctx->zone_green_y_mm) <= ctx->dynamic_zone_radius_mm;
#if (BSP_ARENA_TEST_BOX != 0)
        /* Also exclude full left/right drop strips behind/around zones to ignore arena corners */
        if (can_y <= ctx->zone_red_y_mm + 45.0f) {
            in_red_zone = true;
        }
        if (can_y >= ctx->zone_green_y_mm - 45.0f) {
            in_green_zone = true;
        }
#endif
        bool inside_table = true;
#if (BSP_LIDAR_FILTER_INSIDE_TABLE != 0)
        float m = ctx->dynamic_table_margin_mm;
        inside_table = (can_x >= ctx->table_x_min_mm + m) &&
                       (can_x <= ctx->table_x_max_mm - m) &&
                       (can_y >= ctx->table_y_min_mm + m) &&
                       (can_y <= ctx->table_y_max_mm - m);
#endif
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

/* Segment 360-deg LiDAR point cloud into clusters and find closest valid can */
static void bsp_lidar_scan_clusters(const bsp_ctx_t *ctx, lidar_scan_res_t *res) {
    res->best_can_dist  = 65535;
    res->best_can_angle = 0;
    res->best_can_width = 0;
    res->best_any_dist  = 65535;
    res->best_any_angle = 0;
    res->best_any_width = 0;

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

#if (BSP_NEOPIXEL_ENABLE != 0)
    if (ctx->neopixel_ok &&
        ctx->np_anim != BSP_NP_OFF &&
        ctx->np_anim != BSP_NP_SOLID &&
        (int32_t)(now - ctx->last_np_ms) >= 40) {
        ctx->last_np_ms = now;
        bsp_neopixel_render_frame(ctx, now);
    }
#endif

    if (ctx->lidar_ok) {
        /* Soft-start LiDAR motor PWM (0 -> 65% over ~130 ms) to limit 5V Boost inrush */
        if (ctx->lidar_motor_on && ctx->lidar_pwm_cur < 65u) {
            ctx->lidar_pwm_cur = (ctx->lidar_pwm_cur + 5u > 65u) ? 65u : (uint8_t)(ctx->lidar_pwm_cur + 5u);
            if (htim16.Instance != NULL) {
                __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, ctx->lidar_pwm_cur);
            }
        }
        YDLIDAR_X2_Process(&ctx->lidar);
    }

    /* 3. Inbound BLE & VCP command parsers + HAL_BUSY RX auto-recovery */
    if (ctx->ble_ok) {
        if (ctx->ble.huart->RxState == HAL_UART_STATE_READY) {
            (void)HAL_UART_Receive_IT(ctx->ble.huart, &ctx->ble.rx_byte, 1);
        }
        if (BLE_HasCommand(&ctx->ble)) {
            char cmd_str[BLE_CMD_MAX_LEN] = {0};
            ble_command_type_t cmd_type = BLE_GetCommand(&ctx->ble, cmd_str, sizeof(cmd_str));
#if BSP_SPEED_TEST
            bsp_speed_test_command(ctx, cmd_type, cmd_str);
#endif
            app_post_event((app_event_t){.type = EVT_BLE_CMD, .data = (int32_t)cmd_type});
        }
    }
#if (BMO_DEBUG_ENABLE != 0)
    if (ctx->vcp_cmd_ok) {
        if (ctx->vcp_cmd.huart->RxState == HAL_UART_STATE_READY) {
            (void)HAL_UART_Receive_IT(ctx->vcp_cmd.huart, &ctx->vcp_cmd.rx_byte, 1);
        }
        if (BLE_HasCommand(&ctx->vcp_cmd)) {
            char cmd_str[BLE_CMD_MAX_LEN] = {0};
            ble_command_type_t cmd_type = BLE_GetCommand(&ctx->vcp_cmd, cmd_str, sizeof(cmd_str));
            printf("[VCP] Command: '%s'\r\n", cmd_str);
#if BSP_SPEED_TEST
            bsp_speed_test_command(ctx, cmd_type, cmd_str);
#endif
            app_post_event((app_event_t){.type = EVT_BLE_CMD, .data = (int32_t)cmd_type});
        }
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

    bool tof_updated = false;
    bool color_updated = false;

    /* 5b. ToF Distance Sensors (100 ms)
     * - Center ToF (PB13 -> 0x32): Dedicated Can / Gripper sensor inside the jaw.
     * - Left ToF (PC2 -> 0x30) & Right ToF (PC3 -> 0x31): Downward-facing Cliff sensors.
     */
    if ((int32_t)(now - ctx->last_tof_ms) >= BSP_TOF_PERIOD_MS) {
        ctx->last_tof_ms = now;
        tof_updated = true;

        if (ctx->tof_left_ok) {
            ctx->tof_left_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_left, NULL);
        }
        if (ctx->tof_right_ok) {
            ctx->tof_right_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_right, NULL);
        }
        if (ctx->tof_center_ok) {
            ctx->tof_center_mm = VL53L0X_ReadDistanceContinuous(&ctx->tof_center, NULL);
        }

#if (BSP_TOF_CLIFF_ENABLE != 0)
        /* Cliff / Table edge safety brake (floor distance > BSP_TOF_CLIFF_MM) */
        if (ctx->tof_left_ok && ctx->tof_left_mm > BSP_TOF_CLIFF_MM && ctx->tof_left_mm < 60000) {
            bsp_motors_brake();
        }
        if (ctx->tof_right_ok && ctx->tof_right_mm > BSP_TOF_CLIFF_MM && ctx->tof_right_mm < 60000) {
            bsp_motors_brake();
        }
#endif
    }

    /* 6. APDS-9960 Color & close-range Proximity sensor read (every 100 ms) */
    if (ctx->color_ok && (int32_t)(now - ctx->last_color_ms) >= BSP_COLOR_PERIOD_MS) {
        ctx->last_color_ms = now;
        if (APDS9960_ReadData(&ctx->color, &ctx->color_data)) {
            color_updated = true;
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

    /* 6b. Close-range Can-in-Gripper Fusion (strict AND: ToF_C < 60 mm AND APDS Prox >= 180) */
    if (tof_updated || color_updated) {
        bool tof_hit  = (ctx->tof_center_ok && ctx->tof_center_mm > 0 &&
                         ctx->tof_center_mm < BSP_TOF_GRIPPER_MM);
        bool apds_hit = (ctx->color_ok && ctx->color_data.proximity >= BSP_APDS_PROX_GRIPPER);
        if (tof_hit && apds_hit) {
            app_post_event((app_event_t){.type = EVT_TOF_OBJECT, .data = (int32_t)ctx->tof_center_mm});
        }
    }

    /* 7. Battery & Charger monitoring (BQ25896 first so USB status is fresh for BQ27220 check) */
    if ((int32_t)(now - ctx->last_power_ms) >= BSP_POWER_PERIOD_MS) {
        ctx->last_power_ms = now;

        if (ctx->charger_ok) {
            bool prev_usb = bsp_power_is_usb_connected();
            (void)BQ25896_Update(&ctx->charger);
            bool cur_usb = bsp_power_is_usb_connected();
            if (cur_usb != prev_usb) {
                printf("[PWR] %s (PG:%u VBUS_STAT:%u VBUS:%u mV)\r\n",
                       cur_usb ? "USB connected" : "USB unplugged -> Battery mode",
                       (unsigned)ctx->charger.power_good,
                       (unsigned)ctx->charger.vbus_status,
                       (unsigned)ctx->charger.vbus_mv);
            }
            /* Auto re-arm 5V Boost if USB was unplugged after boot (OTG needs a clean 0->1 transition) */
            if (ctx->boost_desired && !cur_usb && ctx->charger.vbus_status == BQ_VBUS_NONE) {
                uint8_t flt = ctx->charger.fault_latched | ctx->charger.fault_current;
                (void)BQ25896_SetBoostMode(&ctx->charger, false);
                vTaskDelay(pdMS_TO_TICKS(5));
                (void)BQ25896_SetBoostMode(&ctx->charger, true);
                vTaskDelay(pdMS_TO_TICKS(40));
                (void)BQ25896_Update(&ctx->charger);
                printf("[BSP] 5V Boost re-arm (ST:%u VBUS:%umV VSYS:%umV FLT:0x%02X)\r\n",
                       (unsigned)ctx->charger.vbus_status, (unsigned)ctx->charger.vbus_mv,
                       (unsigned)ctx->charger.vsys_mv, (unsigned)flt);
            }
        }
        if (ctx->fuel_gauge_ok) {
            (void)BQ27220_Update(&ctx->fuel_gauge);
            if (!bsp_power_is_usb_connected() &&
                (ctx->fuel_gauge.terminate_discharge || ctx->fuel_gauge.sys_down)) {
                app_post_event((app_event_t){
                    .type = EVT_BATTERY_LOW,
                    .data = (int32_t)ctx->fuel_gauge.voltage_mv
                });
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

static void bsp_neopixel_render_frame(bsp_ctx_t *ctx, uint32_t now_ms) {
#if (BSP_NEOPIXEL_ENABLE != 0)
    if (!ctx->neopixel_ok || np_led_is_busy()) {
        return;
    }

    uint32_t t = now_ms - ctx->np_anim_start_ms;
    uint32_t bright = (uint32_t)BSP_NEOPIXEL_BRIGHTNESS_PCT;
    if (bright > 100u) bright = 100u;

    for (uint8_t i = 0; i < NUM_PIXELS; i++) {
        uint8_t br = ctx->np_base_r;
        uint8_t bg = ctx->np_base_g;
        uint8_t bb = ctx->np_base_b;
        uint32_t fac = 0u;

        switch (ctx->np_anim) {
        case BSP_NP_BOOT_RAINBOW:
        case BSP_NP_VICTORY_RAINBOW: {
            uint32_t div = (ctx->np_anim == BSP_NP_VICTORY_RAINBOW) ? 3u : 5u;
            uint8_t rr, rg, rb;
            hsv_to_rgb((int)((i * 30u + t / div) % 360u), 255, (int)((255u * bright) / 100u), &rr, &rg, &rb);
            np_led_set_RGB(i, rr, rg, rb);
            continue;
        }
        case BSP_NP_IDLE_BREATHE:
        case BSP_NP_RELEASE_BREATHE: {
            uint32_t cyc = t % 2400u;
            uint32_t tri = (cyc < 1200u) ? cyc : (2400u - cyc);
            fac = 38u + (tri * 217u) / 1200u;
            break;
        }
        case BSP_NP_IDLE_TART:
            if (((t / 100u) % 2u) == 0u) {
                br = 255u; bg = 65u; bb = 0u;
                fac = 255u;
            } else {
                br = 255u; bg = 0u; bb = 0u;
                fac = 45u;
            }
            break;
        case BSP_NP_MAP_RADAR:
        case BSP_NP_SEARCH_COMET: {
            uint32_t step_ms = (ctx->np_anim == BSP_NP_MAP_RADAR) ? 100u : 80u;
            uint8_t head = (uint8_t)((t / step_ms) % NUM_PIXELS);
            uint8_t trail = (ctx->np_anim == BSP_NP_MAP_RADAR) ? 4u : 5u;
            uint8_t dist = (uint8_t)((head - i + NUM_PIXELS) % NUM_PIXELS);
            fac = (dist == 0u) ? 255u : ((dist < trail) ? ((uint32_t)(trail - dist) * 200u) / trail : 10u);
            break;
        }
        case BSP_NP_APPROACH_ARC: {
            uint32_t cyc = t % 700u;
            uint32_t tri = (cyc < 350u) ? cyc : (700u - cyc);
            uint32_t pulse = 150u + (tri * 105u) / 350u;
            if (i == 0u || i == 1u || i == 11u)      fac = pulse;
            else if (i == 2u || i == 10u)            fac = pulse / 3u;
            else                                     fac = 0u;
            break;
        }
        case BSP_NP_GRAB_CHASE:
            fac = (((t / 125u) % 2u) == 0u) ? 255u : 50u;
            break;
        case BSP_NP_DELIVER_COMET: {
            uint8_t h1 = (uint8_t)((t / 100u) % NUM_PIXELS);
            uint8_t h2 = (uint8_t)((h1 + 6u) % NUM_PIXELS);
            uint8_t d1 = (uint8_t)((h1 - i + NUM_PIXELS) % NUM_PIXELS);
            uint8_t d2 = (uint8_t)((h2 - i + NUM_PIXELS) % NUM_PIXELS);
            uint8_t d  = (d1 < d2) ? d1 : d2;
            fac = (d < 4u) ? ((uint32_t)(4u - d) * 63u) : 0u;
            break;
        }
        case BSP_NP_AVOID_BLINK:
            fac = ((i % 2u) == ((t / 250u) % 2u)) ? 255u : 20u;
            break;
        case BSP_NP_CHARGING_GAUGE: {
            uint8_t lit = (uint8_t)((t / 250u) % NUM_PIXELS) + 1u;
            fac = (i < lit) ? 220u : 15u;
            break;
        }
        case BSP_NP_POWER_OFF_FADE:
            fac = (t >= 950u) ? 0u : ((950u - t) * 255u) / 950u;
            break;
        case BSP_NP_ERROR_SOS: {
            uint8_t ph = (uint8_t)((t / 85u) % 4u);
            fac = (ph == 0u || ph == 2u) ? 255u : 0u;
            break;
        }
        default:
            fac = 0u;
            break;
        }

        uint8_t r = (uint8_t)(((uint32_t)br * fac * bright) / 25500u);
        uint8_t g = (uint8_t)(((uint32_t)bg * fac * bright) / 25500u);
        uint8_t b = (uint8_t)(((uint32_t)bb * fac * bright) / 25500u);
        np_led_set_RGB(i, r, g, b);
    }
    np_led_render();
#else
    (void)ctx;
    (void)now_ms;
#endif
}

void bsp_neopixel_set_rgb(uint8_t r, uint8_t g, uint8_t b) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->np_anim = BSP_NP_SOLID;
#if (BSP_NEOPIXEL_ENABLE != 0)
    np_led_set_all_RGB(r, g, b);
    np_led_render();
#else
    (void)r;
    (void)g;
    (void)b;
    np_led_clear();
#endif
}

void bsp_neopixel_set_anim(bsp_neopixel_anim_t anim, uint8_t r, uint8_t g, uint8_t b) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->np_anim = anim;
    ctx->np_base_r = r;
    ctx->np_base_g = g;
    ctx->np_base_b = b;
    ctx->np_anim_start_ms = HAL_GetTick();
    ctx->last_np_ms = ctx->np_anim_start_ms;
#if (BSP_NEOPIXEL_ENABLE != 0)
    if (anim == BSP_NP_OFF) {
        np_led_clear();
    } else if (anim == BSP_NP_SOLID) {
        bsp_neopixel_set_rgb(r, g, b);
    } else {
        bsp_neopixel_render_frame(ctx, ctx->np_anim_start_ms);
    }
#else
    np_led_clear();
#endif
}

void bsp_neopixel_clear(void) {
    bsp_ctx.np_anim = BSP_NP_OFF;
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
    if (!enable) {
        ctx->lidar_pwm_cur = 0;
        if (htim16.Instance != NULL) {
            __HAL_TIM_SET_COMPARE(&htim16, TIM_CHANNEL_1, 0);
        }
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
    if (ctx->buzzer_ok && ctx->buzzer_enabled && sound_id < (uint8_t)BMO_SOUND_COUNT) {
        BUZZER_PlaySound(&ctx->buzzer, (bmo_sound_t)sound_id);
    }
}

void bsp_buzzer_stop(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->buzzer_ok) {
        BUZZER_Stop(&ctx->buzzer);
    }
}

void bsp_buzzer_set_enabled(bool enable) {
    bsp_ctx_t *ctx = &bsp_ctx;
    ctx->buzzer_enabled = enable;
    if (!enable && ctx->buzzer_ok) {
        BUZZER_Stop(&ctx->buzzer);
    }
}

bool bsp_buzzer_is_enabled(void) {
    return bsp_ctx.buzzer_enabled;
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
    return ctx->tof_center_ok ? ctx->tof_center_mm : 65535u;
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
    /* PG_STAT (REG0B bit 2) is hardware-asserted ONLY when a valid external USB/adapter
     * is present (always 0 in battery-only or 5V OTG boost mode, immune to stale VBUS ADC). */
    return ctx->charger.power_good && (ctx->charger.vbus_status != BQ_VBUS_OTG);
}

bool bsp_power_has_battery(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (ctx->fuel_gauge_ok) {
        return (ctx->fuel_gauge.voltage_mv >= 2500u);
    }
    if (ctx->charger_ok) {
        return (!bsp_power_is_usb_connected()) ||
               (ctx->charger.charge_status == BQ_CHRG_PRECHARGE) ||
               (ctx->charger.charge_status == BQ_CHRG_FAST_CHARGE) ||
               (ctx->charger.charge_status == BQ_CHRG_DONE);
    }
    return false;
}

uint8_t bsp_power_get_charge_status(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->charger_ok ? (uint8_t)ctx->charger.charge_status : 0;
}

uint16_t bsp_power_get_charge_ma(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    return ctx->charger_ok ? ctx->charger.ichg_ma : 0;
}

void bsp_power_get_debug(uint8_t *vbus_stat, uint16_t *vbus_mv, uint16_t *vsys_mv, uint8_t *fault) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (vbus_stat != NULL) *vbus_stat = ctx->charger_ok ? (uint8_t)ctx->charger.vbus_status : 0u;
    if (vbus_mv   != NULL) *vbus_mv   = ctx->charger_ok ? ctx->charger.vbus_mv : 0u;
    if (vsys_mv   != NULL) *vsys_mv   = ctx->charger_ok ? ctx->charger.vsys_mv : 0u;
    if (fault     != NULL) *fault     = ctx->charger_ok ? (uint8_t)(ctx->charger.fault_latched | ctx->charger.fault_current) : 0u;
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

#if (BSP_WALL_AUTO_ENABLE != 0)
/* Direct cardinal-sector wall detector (+/-10 deg around 0, 90, 180, 270 deg).
 * Works even inside a fully closed box where all 4 walls touch at 90-deg corners! */
static uint16_t bsp_measure_cardinal_wall(const uint16_t *dists, uint16_t center_deg, uint16_t max_dist_mm) {
    uint16_t samples[21];
    uint8_t n = 0;

    for (int d_ang = -10; d_ang <= 10; d_ang++) {
        uint16_t idx = (uint16_t)((center_deg + 360 + d_ang) % 360);
        uint16_t raw = dists[idx];
        if (raw >= BSP_LIDAR_MIN_DIST_MM && raw <= max_dist_mm) {
            float proj = (float)raw * cosf((float)d_ang * 0.01745329f);
            if (proj >= (float)BSP_WALL_MIN_DIST_MM && proj <= (float)max_dist_mm) {
                samples[n++] = (uint16_t)(proj + 0.5f);
            }
        }
    }

    if (n < 8u) {
        return 0u; /* Too few rays -> open space */
    }

    for (uint8_t i = 1u; i < n; i++) {
        uint16_t key = samples[i];
        int j = (int)i - 1;
        while (j >= 0 && samples[j] > key) {
            samples[j + 1] = samples[j];
            j--;
        }
        samples[j + 1] = key;
    }

    /* 60th percentile resists a small can sitting in front of the wall */
    uint16_t ref = samples[(uint8_t)((n * 3u) / 5u)];
    uint16_t tol = (uint16_t)(ref / 12u + 35u);
    uint32_t sum = 0;
    uint8_t inliers = 0;
    for (uint8_t i = 0u; i < n; i++) {
        uint16_t diff = (samples[i] > ref) ? (samples[i] - ref) : (ref - samples[i]);
        if (diff <= tol) {
            sum += samples[i];
            inliers++;
        }
    }

    if (inliers < 8u) {
        return 0u; /* Not a flat continuous wall */
    }
    return (uint16_t)(sum / inliers);
}
#endif /* BSP_WALL_AUTO_ENABLE */

void bsp_pose_reset_and_calibrate(void) {
    bsp_ctx_t *ctx = &bsp_ctx;
    bool running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    uint16_t wall_l = 0, wall_r = 0, wall_f = 0, wall_b = 0;

#if (BSP_WALL_AUTO_ENABLE != 0)
    if (running && ctx->lidar_ok) {
        wall_l = bsp_measure_cardinal_wall(ctx->lidar.distances, 270u, BSP_WALL_MAX_Y_SPAN_MM);
        wall_r = bsp_measure_cardinal_wall(ctx->lidar.distances,  90u, BSP_WALL_MAX_Y_SPAN_MM);
        wall_f = bsp_measure_cardinal_wall(ctx->lidar.distances,   0u, BSP_WALL_MAX_X_SPAN_MM);
        wall_b = bsp_measure_cardinal_wall(ctx->lidar.distances, 180u, BSP_WALL_MAX_X_SPAN_MM);
    }
#endif

    uint32_t span_y = (uint32_t)wall_l + (uint32_t)wall_r;
    uint32_t span_x = (uint32_t)wall_f + (uint32_t)wall_b;
    bool y_walls = (wall_l >= BSP_WALL_MIN_DIST_MM && wall_r >= BSP_WALL_MIN_DIST_MM &&
                    span_y >= BSP_WALL_MIN_SPAN_MM && span_y <= BSP_WALL_MAX_Y_SPAN_MM);
    bool x_walls = (wall_f >= BSP_WALL_MIN_DIST_MM && wall_b >= BSP_WALL_MIN_DIST_MM &&
                    span_x >= BSP_WALL_MIN_SPAN_MM && span_x <= BSP_WALL_MAX_X_SPAN_MM);

    if (running) {
        taskENTER_CRITICAL();
    }

    if (ctx->encoders_ok) {
        Encoder_Reset(&ctx->enc_left);
        Encoder_Reset(&ctx->enc_right);
    }
    ctx->prev_enc_left_mm        = 0.0f;
    ctx->prev_enc_right_mm       = 0.0f;
    ctx->prev_imu_yaw_deg        = ctx->imu_ok ? -ctx->imu.yaw : 0.0f;
    ctx->pose_heading_deg        = 0.0f;
    ctx->pose_x_mm               = 0.0f;
    ctx->pose_y_mm               = 0.0f;

    ctx->table_x_min_mm          = -0.5f * (float)BSP_TABLE_LENGTH_MM;
    ctx->table_x_max_mm          =  0.5f * (float)BSP_TABLE_LENGTH_MM;
    ctx->table_y_min_mm          = -0.5f * (float)BSP_TABLE_WIDTH_MM;
    ctx->table_y_max_mm          =  0.5f * (float)BSP_TABLE_WIDTH_MM;
    ctx->zone_red_x_mm           = (float)BSP_ZONE_RED_X_MM;
    ctx->zone_red_y_mm           = (float)BSP_ZONE_RED_Y_MM;
    ctx->zone_green_x_mm         = (float)BSP_ZONE_GREEN_X_MM;
    ctx->zone_green_y_mm         = (float)BSP_ZONE_GREEN_Y_MM;
    ctx->dynamic_zone_radius_mm  = (float)BSP_ZONE_RADIUS_MM;
    ctx->dynamic_table_margin_mm = (float)BSP_TABLE_MARGIN_MM;
    ctx->ignored_can_count       = 0;
    ctx->walls_calibrated        = (x_walls || y_walls);

    if (y_walls) {
        float full_w = (float)span_y;
        float half_w = 0.5f * full_w;
        float z_off  = 0.14f * full_w;
        if (z_off < 65.0f)  z_off = 65.0f;
        if (z_off > 150.0f) z_off = 150.0f;
        float z_rad  = 0.18f * full_w;
        if (z_rad < 75.0f)  z_rad = 75.0f;
        if (z_rad > 200.0f) z_rad = 200.0f;

        ctx->pose_y_mm               = (float)wall_l - half_w;
        ctx->table_y_min_mm          = -half_w;
        ctx->table_y_max_mm          =  half_w;
        ctx->zone_red_y_mm           = -half_w + z_off;
        ctx->zone_green_y_mm         =  half_w - z_off;
        ctx->dynamic_zone_radius_mm  =  z_rad;
        ctx->dynamic_table_margin_mm =  35.0f;
    }

    if (x_walls) {
        float half_l = 0.5f * (float)span_x;
        ctx->pose_x_mm               = (float)wall_b - half_l;
        ctx->table_x_min_mm          = -half_l;
        ctx->table_x_max_mm          =  half_l;
        ctx->dynamic_table_margin_mm =  35.0f;
    }

    float px   = ctx->pose_x_mm;
    float py   = ctx->pose_y_mm;
    float ry_z = ctx->zone_red_y_mm;
    float gy_z = ctx->zone_green_y_mm;
    uint16_t lx = (uint16_t)(ctx->table_x_max_mm - ctx->table_x_min_mm + 0.5f);
    uint16_t wy = (uint16_t)(ctx->table_y_max_mm - ctx->table_y_min_mm + 0.5f);

    if (running) {
        taskEXIT_CRITICAL();
        char msg[144];
        if (x_walls || y_walls) {
            snprintf(msg, sizeof(msg),
                     "[POSE] WALLS OK %ux%u mm (L:%u R:%u F:%u B:%u) -> Pose (%ld, %ld) | Zones Y: R=%ld G=%ld\r\n",
                     lx, wy, wall_l, wall_r, wall_f, wall_b,
                     (long)lroundf(px), (long)lroundf(py), (long)lroundf(ry_z), (long)lroundf(gy_z));
        } else {
            snprintf(msg, sizeof(msg),
                     "[POSE] FREE MODE -> Default %ux%u mm, Pose (0, 0) | Zones Y: R=%ld G=%ld mm\r\n",
                     lx, wy, (long)lroundf(ry_z), (long)lroundf(gy_z));
        }
        printf("%s", msg);
        bsp_ble_send(msg);
    }
}

bool bsp_pose_is_wall_calibrated(void) {
    return bsp_ctx.walls_calibrated;
}

void bsp_get_arena_size_mm(uint16_t *length_x_mm, uint16_t *width_y_mm) {
    bsp_ctx_t *ctx = &bsp_ctx;
    if (length_x_mm != NULL) {
        *length_x_mm = (uint16_t)(ctx->table_x_max_mm - ctx->table_x_min_mm + 0.5f);
    }
    if (width_y_mm != NULL) {
        *width_y_mm = (uint16_t)(ctx->table_y_max_mm - ctx->table_y_min_mm + 0.5f);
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

    printf("[POSE] Ignored can saved at (%ld, %ld) mm (total ignored: %u)\r\n",
           (long)lroundf(can_x), (long)lroundf(can_y), total);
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
        if (fabsf(heading_error_deg) <= 2.5f) {
            bsp_motors_brake();
            return;
        }
        float turn_mm_s = heading_error_deg * 2.5f;
        if (turn_mm_s > 0.0f) {
            if (turn_mm_s < 45.0f)       turn_mm_s = 45.0f;
            else if (turn_mm_s > 110.0f) turn_mm_s = 110.0f;
        } else {
            if (turn_mm_s > -45.0f)       turn_mm_s = -45.0f;
            else if (turn_mm_s < -110.0f) turn_mm_s = -110.0f;
        }
        bsp_motors_set_target_speed(turn_mm_s, -turn_mm_s);
        return;
    }

    float turn_mm_s = heading_error_deg * 3.2f;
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
        case INT_TOF_C_Pin:
            // Center ToF measurement ready
            break;
        case COLOR_INT_Pin:
            // Can optical proximity detection
            break;
        default:
            break;
    }
}
*/
