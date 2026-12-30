#include "bot.h"
#include <stdatomic.h>
#include <string.h>
#include "esp_apa_doa.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static QueueHandle_t pcm_queue, observations;
static atomic_bool wake, voice, capture;
static atomic_uint silent_until;
static esp_apa_doa_handle_t doa;

void follow_wake(void) { atomic_store(&wake, true); }
void follow_voice(bool speaking) { atomic_store(&voice, speaking); }
void follow_playback(void) { atomic_store(&silent_until, (unsigned)clock_ms() + 350); }

// One audio producer, no allocations, never wait for the DOA worker.
void follow_feed(const int16_t *lr, int frames)
{
    static pcm_t block;
    static int used;
    if (!atomic_load(&capture)) {
        used = 0;
        ++block.seq;
        return;
    }
    while (frames > 0) {
        int n = frames < BLOCK - used ? frames : BLOCK - used;
        memcpy(block.lr + used * 2, lr, n * 2 * sizeof(int16_t));
        used += n;
        frames -= n;
        lr += 2 * n;
        if (used == BLOCK) {
            used = 0;
            ++block.seq;
            block.ms = clock_ms();
            xQueueSend(pcm_queue, &block, 0);
        }
    }
}

static void analyze(void *unused)
{
    pcm_t b;
    unsigned previous = 0;
    int warm = 0;
    for (;;) {
        if (!xQueueReceive(pcm_queue, &b, portMAX_DELAY)) continue;
        if (!atomic_load(&capture) || clock_ms() - b.ms > 80) continue;
        if (b.seq != previous + 1 || warm == 0) {
            ESP_ERROR_CHECK(esp_apa_doa_reset(doa));
            warm = 0;
        }
        previous = b.seq;
        esp_apa_doa_result_t r = {0};
        if (esp_apa_doa_process(doa, b.lr, 2 * BLOCK, &r) != ESP_OK) {
            warm = 0;
            continue;
        }
        if (warm < 3) { ++warm; continue; }
        observation_t o = {.ms=b.ms, .voice=atomic_load(&voice), .valid=r.valid,
                           .doa=r.azimuth_deg, .quality=r.quality};
        xQueueSend(observations, &o, 0);
    }
}

// Motor supervision must keep running even if the DSP or network stalls.
static void control(void *unused)
{
    tracker_t s = {0};
    float target = 0;
    bool moving = false;
    int64_t resume = 0, armed_at = 0;
    TickType_t tick = xTaskGetTickCount();
    for (;;) {
        int64_t now = clock_ms();
        float head = motor_sample();
        if (atomic_exchange(&wake, false)) {
            s = (tracker_t){.active=true, .last_speech=now};
            armed_at = now;
            moving = false;
            ESP_LOGI("follow", "wake: armed");
        }
        track_expire(&s, now, CONFIG_BOT_TIMEOUT * 1000);
        bool listening = bot_listening();
        if (!listening) atomic_store(&voice, false);
        unsigned until = atomic_load(&silent_until);
        bool allowed = s.active && listening && (!until || (int32_t)((unsigned)now - until) >= 0);
        if (until && (int32_t)((unsigned)now - until) >= 0)
            atomic_compare_exchange_strong(&silent_until, &until, 0);
        bool ready = allowed && !moving && now >= resume;
        atomic_store(&capture, ready);
        if (!ready) s.count = 0;
        observation_t o;
        while (xQueueReceive(observations, &o, 0)) {
            if (!ready || moving || o.ms < armed_at || o.ms < resume || now - o.ms > 100) continue;
            if (track_push(&s, o, head, CONFIG_BOT_TRAVEL, &target)) {
                ESP_LOGI("follow", "DOA %.1f head %.1f target %.1f", o.doa, head, target);
                moving = true;
            }
        }
        bool drove = motor_step(head, target, moving && allowed, now);
        if (moving) {
            atomic_store(&capture, false);
            resume = now + 250;
        }
        moving = drove;
        xTaskDelayUntil(&tick, pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);
    }
}

void follow_start(void)
{
    esp_apa_doa_cfg_t cfg = ESP_APA_DOA_CFG_DEFAULT();
    const float xy[2][2] = ESP_APA_DOA_MIC_POS_LINEAR(0.04671f);
    memcpy(cfg.mic_pos, xy, sizeof(xy));
    cfg.mic_num = 2;
    cfg.sample_rate_hz = RATE;
    cfg.window_samples = 512;
    cfg.analysis_stride = 1;
    cfg.fmax_hz = 2500;
    pcm_queue = xQueueCreate(5, sizeof(pcm_t));
    observations = xQueueCreate(6, sizeof(observation_t));
    if (!pcm_queue || !observations || esp_apa_doa_create(&cfg, &doa) != ESP_OK ||
        xTaskCreate(analyze, "doa", 8192, NULL, 4, NULL) != pdPASS ||
        xTaskCreate(control, "head", 4096, NULL, 6, NULL) != pdPASS)
        ESP_LOGE("follow", "tracking unavailable; driver remains asleep");
}
