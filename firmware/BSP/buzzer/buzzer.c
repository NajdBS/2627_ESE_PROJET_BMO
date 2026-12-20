/**
  ******************************************************************************
  * @file    buzzer.c
  * @brief   Passive Buzzer driver with musical notes & BMO sound effects
  ******************************************************************************
  */

#include "buzzer.h"
#include <string.h>

#define BUZZER_TIMER_CLOCK_HZ  1000000UL  /* 1 MHz tick (Prescaler = 170-1) */

/* Predefined Melodies for BMO */
static const buzzer_note_t s_sound_boot[] = {
    { 988, 100 }, { 1319, 480 }, { NOTE_SILENCE, 240 },
    { 392, 320 }, { NOTE_SILENCE, 160 }, { 392, 320 }, { NOTE_SILENCE, 160 },
    { 466, 320 }, { 523, 320 }, { 392, 320 }, { NOTE_SILENCE, 160 },
    { 392, 320 }, { NOTE_SILENCE, 160 }, { 349, 320 }, { 370, 320 },
    { 932, 160 }, { 784, 160 }, { 587, 960 }, { NOTE_SILENCE, 160 },
    { 932, 160 }, { 784, 160 }, { 554, 960 }, { NOTE_SILENCE, 160 },
    { 932, 160 }, { 784, 160 }, { 523, 960 }, { 466, 160 }, { 523, 320 }
};

static const buzzer_note_t s_sound_can_found[] = {
    { 988, 100 }, { 1319, 480 }
};

static const buzzer_note_t s_sound_grip_success[] = {
    { 523,  45 }, { 392,  45 }, { 523,  45 }, { 659,  45 }, { 784,  45 },
    { 1047, 45 }, { 784,  45 }, { 415,  45 }, { 523,  45 }, { 622,  45 },
    { 831,  45 }, { 1047, 45 }, { 1245, 45 }, { 831,  45 }, { 466,  45 },
    { 587,  45 }, { 698,  45 }, { 932,  45 }, { 1175, 45 }, { 1397, 45 },
    { 932,  45 }, { 1047, 110 }
};

static const buzzer_note_t s_sound_can_dropped[] = {
    { 1319, 130 }, { 1568, 130 }, { 2637, 130 },
    { 2093, 130 }, { 2349, 130 }, { 3136, 260 }
};

static const buzzer_note_t s_sound_error[] = {
    { 650,  60 }, { 750,  60 }, { 860,  60 }, { 980,  60 }, { 1100, 60 },
    { 1220, 60 }, { 1350, 60 }, { 1220, 60 }, { 1100, 60 }, { 980,  60 },
    { 860,  60 }, { 750,  60 }, { 650,  60 }, { 750,  60 }, { 860,  60 },
    { 980,  60 }, { 1100, 60 }, { 1220, 60 }, { 1350, 60 }, { 1220, 60 },
    { 1100, 60 }, { 980,  60 }, { 860,  60 }, { 750,  60 }, { 650,  60 }
};

static const buzzer_note_t s_sound_beep_short[] = {
    { 2500, 50 }
};

static const buzzer_note_t s_sound_match_start[] = {
    { 392, 400 }, { 392, 400 }, { 392, 400 }, { 311, 300 }, { 466, 100 },
    { 392, 400 }, { 311, 300 }, { 466, 100 }, { 392, 800 },
    { 587, 400 }, { 587, 400 }, { 587, 400 }, { 622, 300 }, { 466, 100 },
    { 370, 400 }, { 311, 300 }, { 466, 100 }, { 392, 800 }
};

static const buzzer_note_t s_sound_idle_tart[] = {
    { 520,  75 }, { 620,  75 }, { 740,  75 }, { 880,  75 }, { 1040, 75 },
    { 1180, 75 }, { 1120, 75 }, { 1000, 75 }, { 880,  75 }, { 760,  75 },
    { 640,  75 }, { 540,  75 }, { 460,  75 }, { 390,  75 }, { 330,  75 },
    { 280,  75 }, { 160,  60 }, { 110,  90 }, { 145,  50 }, { 95,  150 }
};

static const buzzer_note_t s_sound_avoid[] = {
    { 311, 180 }, { 330, 540 }, { NOTE_SILENCE, 180 }, { 370, 180 },
    { 392, 540 }, { NOTE_SILENCE, 180 }, { 311, 180 }, { 330, 270 },
    { 370, 180 }, { 392, 270 }, { 523, 180 }, { 494, 270 },
    { 330, 180 }, { 392, 270 }
};

/* Doom E1M1 transposed +2 octaves (x4) so notes resonate cleanly on piezo */
static const buzzer_note_t s_sound_victory[] = {
    { 330, 125 }, { 330, 125 }, { 659, 125 }, { 330, 125 }, { 330, 125 },
    { 587, 125 }, { 330, 125 }, { 330, 125 }, { 523, 125 }, { 330, 125 },
    { 330, 125 }, { 466, 125 }, { 330, 125 }, { 330, 125 }, { 494, 125 },
    { 523, 125 }, { 330, 125 }, { 330, 125 }, { 659, 125 }, { 330, 125 },
    { 330, 125 }, { 587, 125 }, { 330, 125 }, { 330, 125 }, { 523, 125 },
    { 330, 125 }, { 330, 125 }, { 466, 760 }
};

static const buzzer_note_t s_sound_map_view[] = {
    { 294, 330 }, { 392, 500 }, { 466, 170 }, { 440, 330 },
    { 392, 670 }, { 587, 330 }, { 523, 1000 }, { 440, 1000 }
};

static const buzzer_note_t s_sound_ui_pwr[] = {
    { 880, 120 }, { NOTE_SILENCE, 60 }, { 659, 160 }, { NOTE_SILENCE, 180 },
    { 880, 120 }, { NOTE_SILENCE, 60 }, { 659, 160 }
};

static void buzzer_start_current_note(buzzer_t *dev, uint32_t now_ms)
{
    uint16_t freq = dev->current_melody[dev->current_note_idx].freq_hz;
    uint16_t dur  = dev->current_melody[dev->current_note_idx].duration_ms;

    BUZZER_SetTone(dev, freq);
    dev->note_start_tick = now_ms;
    dev->note_in_gap = false;

    /* 10% staccato gap [15..35 ms] on musical notes so repeated notes stay distinct */
    if (freq > 0u && dur >= 90u && (dev->current_note_idx + 1u) < dev->melody_length) {
        uint16_t gap = dur / 10u;
        if (gap < 15u) gap = 15u;
        if (gap > 35u) gap = 35u;
        dev->note_duration_ms = dur - gap;
    } else {
        dev->note_duration_ms = dur;
    }
}

bool BUZZER_Init(buzzer_t *dev, TIM_HandleTypeDef *htim, uint32_t channel)
{
    if (!dev || !htim) {
        return false;
    }

    memset(dev, 0, sizeof(buzzer_t));
    dev->htim = htim;
    dev->channel = channel;

    /* Ensure output starts in silence */
    __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, 0);
    HAL_TIM_PWM_Start(dev->htim, dev->channel);

    dev->is_initialized = true;
    dev->is_playing = false;

    return true;
}

void BUZZER_SetTone(buzzer_t *dev, uint16_t freq_hz)
{
    if (!dev || !dev->is_initialized) {
        return;
    }

    if (freq_hz == 0 || freq_hz < 20) {
        /* Silence: 0% duty cycle */
        __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, 0);
    } else {
        uint32_t period = BUZZER_TIMER_CLOCK_HZ / freq_hz;
        if (period < 2) period = 2;
        if (period > 65535) period = 65535;

        __HAL_TIM_SET_AUTORELOAD(dev->htim, period - 1);
        __HAL_TIM_SET_COMPARE(dev->htim, dev->channel, period / 2);
    }
}

void BUZZER_Stop(buzzer_t *dev)
{
    if (!dev || !dev->is_initialized) {
        return;
    }

    BUZZER_SetTone(dev, 0);
    dev->is_playing = false;
    dev->current_melody = NULL;
    dev->melody_length = 0;
    dev->current_note_idx = 0;
    dev->note_in_gap = false;
}

void BUZZER_PlayMelody(buzzer_t *dev, const buzzer_note_t *notes, uint16_t length)
{
    if (!dev || !dev->is_initialized || !notes || length == 0) {
        return;
    }

    dev->current_melody = notes;
    dev->melody_length = length;
    dev->current_note_idx = 0;
    dev->is_playing = true;

    /* Play first note immediately */
    buzzer_start_current_note(dev, HAL_GetTick());
}

void BUZZER_PlaySound(buzzer_t *dev, bmo_sound_t sound)
{
    switch (sound) {
    case BMO_SOUND_BOOT:
        BUZZER_PlayMelody(dev, s_sound_boot, sizeof(s_sound_boot) / sizeof(s_sound_boot[0]));
        break;
    case BMO_SOUND_CAN_FOUND:
        BUZZER_PlayMelody(dev, s_sound_can_found, sizeof(s_sound_can_found) / sizeof(s_sound_can_found[0]));
        break;
    case BMO_SOUND_GRIP_SUCCESS:
        BUZZER_PlayMelody(dev, s_sound_grip_success, sizeof(s_sound_grip_success) / sizeof(s_sound_grip_success[0]));
        break;
    case BMO_SOUND_CAN_DROPPED:
        BUZZER_PlayMelody(dev, s_sound_can_dropped, sizeof(s_sound_can_dropped) / sizeof(s_sound_can_dropped[0]));
        break;
    case BMO_SOUND_ERROR:
        BUZZER_PlayMelody(dev, s_sound_error, sizeof(s_sound_error) / sizeof(s_sound_error[0]));
        break;
    case BMO_SOUND_BEEP_SHORT:
        BUZZER_PlayMelody(dev, s_sound_beep_short, sizeof(s_sound_beep_short) / sizeof(s_sound_beep_short[0]));
        break;
    case BMO_SOUND_MATCH_START:
        BUZZER_PlayMelody(dev, s_sound_match_start, sizeof(s_sound_match_start) / sizeof(s_sound_match_start[0]));
        break;
    case BMO_SOUND_IDLE_TART:
        BUZZER_PlayMelody(dev, s_sound_idle_tart, sizeof(s_sound_idle_tart) / sizeof(s_sound_idle_tart[0]));
        break;
    case BMO_SOUND_AVOID:
        BUZZER_PlayMelody(dev, s_sound_avoid, sizeof(s_sound_avoid) / sizeof(s_sound_avoid[0]));
        break;
    case BMO_SOUND_VICTORY:
        BUZZER_PlayMelody(dev, s_sound_victory, sizeof(s_sound_victory) / sizeof(s_sound_victory[0]));
        break;
    case BMO_SOUND_MAP_VIEW:
        BUZZER_PlayMelody(dev, s_sound_map_view, sizeof(s_sound_map_view) / sizeof(s_sound_map_view[0]));
        break;
    case BMO_SOUND_UI_PWR:
        BUZZER_PlayMelody(dev, s_sound_ui_pwr, sizeof(s_sound_ui_pwr) / sizeof(s_sound_ui_pwr[0]));
        break;
    case BMO_SOUND_NONE:
    default:
        BUZZER_Stop(dev);
        break;
    }
}

void BUZZER_Process(buzzer_t *dev, uint32_t now_ms)
{
    if (!dev || !dev->is_initialized || !dev->is_playing || !dev->current_melody) {
        return;
    }

    if (now_ms - dev->note_start_tick >= dev->note_duration_ms) {
        if (!dev->note_in_gap) {
            uint16_t orig_dur = dev->current_melody[dev->current_note_idx].duration_ms;
            if (orig_dur > dev->note_duration_ms) {
                /* Enter short articulation silence before advancing to next note */
                BUZZER_SetTone(dev, 0);
                dev->note_in_gap = true;
                dev->note_start_tick = now_ms;
                dev->note_duration_ms = orig_dur - dev->note_duration_ms;
                return;
            }
        }

        dev->current_note_idx++;
        if (dev->current_note_idx < dev->melody_length) {
            buzzer_start_current_note(dev, now_ms);
        } else {
            /* Melody ended */
            BUZZER_Stop(dev);
        }
    }
}
