#include "bot.h"
#include <math.h>
#include "esp_adc/adc_oneshot.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"

static adc_oneshot_unit_handle_t adc;
static bool fault, driving;
static int direction;
static int64_t start_ms, probe_ms;
static float start_deg, probe_deg;

static void stop(void)
{
    gpio_set_level(PIN_SLEEP,0);
    if (driving) {
        for (int i=0;i<2;i++) ESP_ERROR_CHECK(ledc_stop(LEDC_LOW_SPEED_MODE,i,0));
    }
    driving=false;
}

static bool trip(const char *reason)
{
    stop();
    if (!fault) ESP_LOGE("motor","LOCKED until reboot: %s",reason);
    fault=true;
    return false;
}

void motor_init(void)
{
    stop();
    adc_oneshot_unit_init_cfg_t u={.unit_id=ADC_UNIT_1};
    adc_oneshot_chan_cfg_t c={.atten=ADC_ATTEN_DB_12,.bitwidth=ADC_BITWIDTH_12};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u,&adc));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc,ADC_CHANNEL_2,&c)); // GPIO3
    ledc_timer_config_t timer={.speed_mode=LEDC_LOW_SPEED_MODE,.timer_num=LEDC_TIMER_0,
        .duty_resolution=LEDC_TIMER_10_BIT,.freq_hz=20000,.clk_cfg=LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&timer));
    const int pins[]={47,21}; // IN1, IN2
    for (int i=0;i<2;i++) {
        ledc_channel_config_t ch={.gpio_num=pins[i],.speed_mode=LEDC_LOW_SPEED_MODE,
            .channel=i,.timer_sel=LEDC_TIMER_0,.duty=0};
        ESP_ERROR_CHECK(ledc_channel_config(&ch));
    }
#ifndef CONFIG_BOT_MOTOR
    ESP_LOGW("motor","OBSERVE ONLY: record raw L/C/R before enabling motor");
#endif
}

float motor_sample(void)
{
    static int n;
    int v[7];
    for (int i=0;i<7;i++) {
        int x;
        if (adc_oneshot_read(adc,ADC_CHANNEL_2,&x)!=ESP_OK) {
            trip("ADC read");
            return NAN;
        }
        int j=i;
        while (j && v[j-1]>x) { v[j]=v[j-1]; --j; }
        v[j]=x;
    }
    float angle=0;
    bool ok=angle_map(v[3],CONFIG_BOT_LEFT,CONFIG_BOT_CENTER,CONFIG_BOT_RIGHT,
                      CONFIG_BOT_TRAVEL,&angle);
#ifdef CONFIG_BOT_MOTOR
    if (!ok || v[5]-v[1]>180) trip("ADC range/noise or missing calibration");
#endif
    if (++n==50 && !driving) {
        ESP_LOGI("head","raw=%d yaw=%.1f calibrated=%d",v[3],ok?angle:0,ok);
    }
    if (n>=50) n=0;
    return fault ? NAN : (ok ? angle : 0);
}

bool motor_step(float head, float target, bool enabled, int64_t now)
{
#ifndef CONFIG_BOT_MOTOR
    enabled=false;
#endif
    if (!enabled || fault || !isfinite(head) || !isfinite(target)) { stop(); return false; }
    float error=target-head;
    if (fabsf(error)<=2 || (driving && direction*error<=0)) { stop(); return false; }
    if (!driving) {
        direction=error>0 ? 1 : -1;
        start_ms=probe_ms=now;
        start_deg=probe_deg=head;
    }
    if (fabsf(target)>CONFIG_BOT_TRAVEL || head*direction>=CONFIG_BOT_TRAVEL)
        return trip("limit");
    if (now-start_ms>=1800 || (head-start_deg)*direction < -2)
        return trip("timeout or wrong direction");
    if (now-probe_ms>=250) {
        if ((head-probe_deg)*direction<1) return trip("no progress");
        probe_ms=now;
        probe_deg=head;
    }
    int ch=direction>0 ? 0 : 1;
#ifdef CONFIG_BOT_REVERSE
    ch^=1;
#endif
    float pct=fminf(CONFIG_BOT_PWM,22+fabsf(error)*1.3f);
    if (ledc_set_duty_and_update(LEDC_LOW_SPEED_MODE,ch,(uint32_t)(pct*10.23f),0)!=ESP_OK)
        return trip("PWM");
    driving=true;
    if (gpio_set_level(PIN_SLEEP,1)!=ESP_OK) return trip("enable");
    return true;
}
