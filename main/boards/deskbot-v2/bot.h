#pragma once
#include "sdkconfig.h"
#include "esp_err.h"
#include "esp_timer.h"
#ifdef __cplusplus
extern "C" {
#endif
#include "track.h"

enum { BLOCK=256, RATE=16000, PIN_SLEEP=48, PIN_POWER=14, PIN_LED=7, PIN_PA=8 };
static inline int64_t clock_ms(void) { return esp_timer_get_time()/1000; }
typedef struct { int16_t lr[BLOCK*2]; int64_t ms; unsigned seq; } pcm_t;
void follow_start(void);
void follow_feed(const int16_t *lr, int frames);
void follow_wake(void);
void follow_voice(bool voice);
void follow_playback(void);
bool bot_listening(void);
void motor_init(void);
float motor_sample(void);
bool motor_step(float head, float target, bool enabled, int64_t now);
void sensors_start(void);
#ifdef __cplusplus
}
#endif
