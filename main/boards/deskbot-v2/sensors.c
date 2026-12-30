#include "bot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "ld2450.h"
#include "r60abd1.h"

// RX diagnostics only. Presence, gas or UART traffic cannot wake/extend tracking.
static bool enabled[3];
static void listen_port(int port, int rx, int baud)
{
    if (!baud) return;
    uart_config_t cfg={.baud_rate=baud,.data_bits=UART_DATA_8_BITS,.parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,.flow_ctrl=UART_HW_FLOWCTRL_DISABLE,.source_clk=UART_SCLK_DEFAULT};
    if (uart_param_config(port,&cfg)!=ESP_OK ||
        uart_set_pin(port,UART_PIN_NO_CHANGE,rx,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK ||
        uart_driver_install(port,4096,0,0,NULL,0)!=ESP_OK) {
        ESP_LOGE("uart","port %d unavailable",port);
        return;
    }
    enabled[port]=true;
}

static void monitor(void *arg)
{
    ld2450_parser_t ld;
    r60_parser_t r;
    ld2450_init(&ld,NULL,NULL);
    r60_init(&r,NULL,NULL);
    uint8_t buf[512];
    int64_t log_at=0, voc_at=0;
    for (;;) {
        int64_t now=clock_ms();
        for (int p=0;p<3;p++) {
            if (!enabled[p]) continue;
            int n=uart_read_bytes(p,buf,sizeof(buf),0);
            if (p==0 && n>0 && now>=voc_at) {
                ESP_LOG_BUFFER_HEX("21VOC raw",buf,n>32?32:n);
                voc_at=now+1000;
            }
            for (int i=0;i<n;i++) {
                if (p==1) ld2450_feed(&ld,buf[i],now);
                if (p==2) r60_feed(&r,buf[i],now);
            }
        }
        if (now>=log_at) {
            log_at=now+1000;
            if (enabled[1]) {
                ESP_LOGI("LD2450","frames=%u bad=%u",(unsigned)ld.frames_ok,(unsigned)ld.frames_bad);
                for (int i=0;i<3;i++) {
                    const ld2450_target_t *t=&ld.status.targets[i];
                    if (t->valid && (uint32_t)now-ld.status.last_update_ms<500)
                        ESP_LOGI("LD2450","%d: x=%d y=%d mm",i,t->x_mm,t->y_mm);
                }
            }
            if (enabled[2]) ESP_LOGI("R60","frames=%u bad=%u last presence=%d",
                (unsigned)r.frames_ok,(unsigned)r.frames_bad,r.frames_ok?(int)r.status.presence:-1);
        }
        vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
    }
}

void sensors_start(void)
{
#ifdef CONFIG_BOT_LD
    listen_port(1,17,256000);
#endif
#ifdef CONFIG_BOT_R60
    listen_port(2,16,115200);
#endif
#if CONFIG_BOT_VOC_BAUD && !defined(CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG)
#error "Keep USB Serial/JTAG as console before enabling UART0"
#endif
    listen_port(0,44,CONFIG_BOT_VOC_BAUD);
    if ((enabled[0] || enabled[1] || enabled[2]) &&
        xTaskCreatePinnedToCore(monitor,"sensors",4096,NULL,3,NULL,0)!=pdPASS)
        ESP_LOGE("uart","monitor task failed");
}
