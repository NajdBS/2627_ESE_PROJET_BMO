/**
  ******************************************************************************
  * @file    buzzer.h
  * @brief   Passive Buzzer driver with musical notes & BMO sound effects
  ******************************************************************************
  */

#ifndef BSP_BUZZER_H
#define BSP_BUZZER_H

#include "main.h"
#include <stdint.h>
#include <stdbool.h>

/* Musical Note Frequencies (Hz) */
#define NOTE_SILENCE 0

/**
  * @brief Predefined BMO robot sound effects
  */
typedef enum {
    BMO_SOUND_NONE = 0,
    BMO_SOUND_BOOT,          /* Power-on Mario Coin + Mission Impossible (8.7 s) */
    BMO_SOUND_CAN_FOUND,     /* Super Mario Coin (0.58 s) */
    BMO_SOUND_GRIP_SUCCESS,  /* Super Mario Power-Up (1.05 s) */
    BMO_SOUND_CAN_DROPPED,   /* Super Mario 1-Up (0.91 s) */
    BMO_SOUND_ERROR,         /* Urgency Siren sweep (1.50 s) */
    BMO_SOUND_BEEP_SHORT,    /* Crisp UI click (2500 Hz, 50 ms) */
    BMO_SOUND_MATCH_START,   /* Star Wars Imperial March Intro (3.20 s) */
    BMO_SOUND_IDLE_TART,     /* Idle 20s Pie Throw whistle + splat (1.55 s) */
    BMO_SOUND_AVOID,         /* Pink Panther sneaky excerpt (3.60 s) */
    BMO_SOUND_VICTORY,       /* Doom E1M1 piezo-transposed excerpt (4.14 s) */
    BMO_SOUND_MAP_VIEW,      /* Harry Potter Hedwig's Theme excerpt (4.33 s) */
    BMO_SOUND_UI_PWR,        /* Light double-beep alarm for PWR/Ship (0.86 s) */
    BMO_SOUND_COUNT
} bmo_sound_t;

/**
  * @brief Musical note structure
  */
typedef struct {
    uint16_t freq_hz;
    uint16_t duration_ms;
} buzzer_note_t;

/**
  * @brief Buzzer device handle
  */
typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    bool is_initialized;
    bool is_playing;

    /* Non-blocking melody playback state */
    const buzzer_note_t *current_melody;
    uint16_t melody_length;
    uint16_t current_note_idx;
    uint32_t note_start_tick;
    uint32_t note_duration_ms;
    bool note_in_gap;
} buzzer_t;

/**
  * @brief  Initialize buzzer driver with specified timer and PWM channel.
  * @param  dev: Pointer to buzzer handle.
  * @param  htim: Timer handle (e.g. &htim17).
  * @param  channel: PWM channel (e.g. TIM_CHANNEL_1).
  * @retval true if initialized successfully.
  */
bool BUZZER_Init(buzzer_t *dev, TIM_HandleTypeDef *htim, uint32_t channel);

/**
  * @brief  Set raw tone frequency (50% duty cycle square wave).
  * @param  dev: Pointer to buzzer handle.
  * @param  freq_hz: Frequency in Hz (0 for silence).
  */
void BUZZER_SetTone(buzzer_t *dev, uint16_t freq_hz);

/**
  * @brief  Silence buzzer and cancel any playing melody immediately.
  * @param  dev: Pointer to buzzer handle.
  */
void BUZZER_Stop(buzzer_t *dev);

/**
  * @brief  Start playing a predefined BMO sound effect non-blockingly.
  * @param  dev: Pointer to buzzer handle.
  * @param  sound: Sound effect identifier.
  */
void BUZZER_PlaySound(buzzer_t *dev, bmo_sound_t sound);

/**
  * @brief  Start playing a custom array of musical notes non-blockingly.
  * @param  dev: Pointer to buzzer handle.
  * @param  notes: Pointer to array of buzzer_note_t.
  * @param  length: Number of notes in melody.
  */
void BUZZER_PlayMelody(buzzer_t *dev, const buzzer_note_t *notes, uint16_t length);

/**
  * @brief  Periodic update function to advance melody notes non-blockingly.
  *         Call regularly from while(1) or BSP_Update().
  * @param  dev: Pointer to buzzer handle.
  * @param  now_ms: Current system tick (HAL_GetTick()).
  */
void BUZZER_Process(buzzer_t *dev, uint32_t now_ms);

#endif /* BSP_BUZZER_H */
