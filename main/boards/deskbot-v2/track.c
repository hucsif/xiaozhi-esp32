#include "track.h"
#include <math.h>
#include <stdlib.h>

// Positive yaw is right. Allow either potentiometer orientation, but no rail readings.
bool angle_map(int raw, int left, int center, int right, float limit, float *angle)
{
    int a = left - center, b = right - center;
    if (a*b >= 0 || abs(a) < 80 || abs(b) < 80 || raw <= 10 || raw >= 4085 ||
        left < 32 || right < 32 || left > 4063 || right > 4063) return false;
    int delta = raw - center;
    *angle = delta*b >= 0 ? limit*delta/b : -limit*delta/a;
    return fabsf(*angle) <= limit + 3;
}

void track_expire(tracker_t *s, int64_t now, int timeout_ms)
{
    if (s->active && now - s->last_speech >= timeout_ms) *s = (tracker_t){0};
}

bool track_push(tracker_t *s, observation_t o, float head, float limit, float *target)
{
    if (!s->active) {
        if (o.wake) *s = (tracker_t){.active=true, .last_speech=o.ms};
        return false; // Never turn on a wake token alone.
    }
    if (o.ms < s->quiet_until || !o.voice || !o.valid || !(o.quality >= 3) ||
        !(o.doa >= 0 && o.doa <= 180) || !isfinite(head)) return false;
    if (o.ms - s->last_point > 100) s->count = 0;
    if (s->count && o.ms - s->last_point < 28) return false;
    s->last_point = o.ms;
    // Convert head-fixed measurement to base coordinates before filtering.
    s->points[s->count++] = head + o.doa - 90;
    if (s->count < 7) return false;
    s->count = 0;
    for (int i=1; i<7; ++i) {
        float x = s->points[i];
        int j=i;
        while (j && s->points[j-1] > x) {
            s->points[j]=s->points[j-1];
            --j;
        }
        s->points[j]=x;
    }
    float median=s->points[3];
    int votes=0;
    for (int i=0; i<7; ++i) votes += fabsf(s->points[i]-median) <= 8;
    if (votes < 5) return false;
    s->last_speech=o.ms; // Even centered speech keeps the session alive.
    *target=fmaxf(-limit, fminf(limit, median));
    if (fabsf(*target-head) < 8) return false;
    s->quiet_until=o.ms+350;
    return true;
}
