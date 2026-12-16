/**
  ******************************************************************************
  * @file    servo.h
  * @brief   RC Servo Motor driver for STM32 HAL
  ******************************************************************************
  */

#ifndef BSP_SERVO_H
#define BSP_SERVO_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

#define SERVO_MIN_PULSE_US       500   /* Pulse width for 0 deg (in us, SER0039 / DMS-MG90) */
#define SERVO_MAX_PULSE_US       2500  /* Pulse width for 180 deg (in us, SER0039 / DMS-MG90) */

/* Calibrated mechanical safety limits for gripper servo */
#define SERVO_ANGLE_MIN_DEG      70    /* Calibrated MIN limit (1278 us) */
#define SERVO_ANGLE_MAX_DEG      120   /* Calibrated MAX limit (1833 us) */

/* Gripper preset angles for 66 mm soda cans */
#define SERVO_GRIPPER_CLOSE_DEG  SERVO_ANGLE_MIN_DEG  /* 70 deg (1278 us): jaws clamped onto can */
#define SERVO_GRIPPER_OPEN_DEG   SERVO_ANGLE_MAX_DEG  /* 120 deg (1833 us): jaws open to receive/release can */

/**
  * @brief Servo instance handle
  */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t           channel;
    uint8_t            angle;
} servo_t;

/**
  * @brief  Initialize servo on timer channel and start PWM output
  * @param  servo: Pointer to servo_t handle
  * @param  htim: Timer handle (e.g. &htim8)
  * @param  channel: Timer channel (e.g. TIM_CHANNEL_1)
  * @retval HAL_OK on success, HAL_ERROR otherwise
  */
HAL_StatusTypeDef SERVO_Init(servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel);

/**
  * @brief  Set servo angle in degrees, clamped to [SERVO_ANGLE_MIN_DEG..SERVO_ANGLE_MAX_DEG] (70..120 deg)
  * @param  servo: Pointer to servo_t handle
  * @param  angle: Target angle in degrees (clamped to 70..120)
  */
void SERVO_SetAngle(servo_t *servo, uint8_t angle);

/**
  * @brief  Set raw PWM pulse width in microseconds (500 to 2500 us)
  * @param  servo: Pointer to servo_t handle
  * @param  pulse_us: Pulse width in us
  */
void SERVO_SetPulse(servo_t *servo, uint16_t pulse_us);

/**
  * @brief  Close gripper jaws to grasp a can
  * @param  servo: Pointer to servo_t handle
  */
void SERVO_Grip(servo_t *servo);

/**
  * @brief  Open gripper jaws to release a can
  * @param  servo: Pointer to servo_t handle
  */
void SERVO_Release(servo_t *servo);

/**
  * @brief  Stop PWM output to relax the servo motor
  * @param  servo: Pointer to servo_t handle
  */
void SERVO_Stop(servo_t *servo);

#endif /* BSP_SERVO_H */
