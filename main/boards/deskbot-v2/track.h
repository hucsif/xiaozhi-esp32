#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int64_t ms;
    bool wake, voice, valid;
    float doa, quality;
} observation_t;

typedef struct {
    bool active;
    int64_t last_speech, last_point, quiet_until;
    unsigned count;
    float points[7];
} tracker_t;

void track_expire(tracker_t *s, int64_t now, int timeout_ms);
bool track_push(tracker_t *s, observation_t o, float head, float limit, float *target);
bool angle_map(int raw, int left, int center, int right, float limit, float *angle);
