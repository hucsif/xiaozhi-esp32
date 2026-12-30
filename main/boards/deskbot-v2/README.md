# Deskbot V2｜Ubuntu 首板指南

这是基于小智 2.5.2 的二代机源码，不是已烧录验证的固件。目标 ESP32-S3 N16R8、ESP-IDF 6.1。使用独立板型 deskbot-v2；不要选择名称也含 Deskbot 的旧 esp32-s3-wroom-1u-n16r8。原工程目录不需复制过来。板级文件位于 main/boards/deskbot-v2。

## 1. 构建

解压到无空格英文路径，安装并激活 ESP-IDF 6.1，首次构建需联网下载组件和资源。在解压的工程根目录执行：

```bash
source ~/esp/esp-idf/export.sh  # 替换成自己的路径
idf.py --version
python3 scripts/build.py --list-boards | grep deskbot-v2
python3 scripts/build.py deskbot-v2 --name deskbot-v2
idf.py size
# 编译成功且确认端口后，首次完整烧录，不能只烧 app
idf.py -p /dev/ttyACM0 flash monitor
```

使用 USB Serial/JTAG（GPIO19/20），退出监视器 Ctrl+]。检查 sdkconfig 中 BOARD_TYPE_DESKBOT_V2、16MB Flash、Octal PSRAM、USE_AFE_WAKE_WORD、USE_AUDIO_PROCESSOR、CODEC_ES7210_SUPPORT、CODEC_ES8311_SUPPORT。沿用 partitions/v2/16m.csv：双 OTA 各 0x3f0000，assets 8 MiB。必须检查实际镜像和资源是否放得下；不要混用离线版分区。不要刷其他板型 OTA。

## 2. 首次联调

1. 断开电机、雷达和 VOC，限流供电。GPIO48 拉低禁能，GPIO14 拉低打开外设电源。LCD：JD9853，240×296，偏移 0/0，RGB565，SPI2 mode 3、20 MHz；CLK11 MOSI12 CS10 DC9 RESET13 BL46。jd9853.inc 对应 STM32 APP/tftlcd/tftlcd.c 中 TFT==201 有效分支。仅用 ST7789 对象提供通用 DCS 窗口写入和显示开关，不调用其初始化。核对四角、红蓝、方向和刷新；花屏先降至 10 MHz。
2. 核对 I²C SDA2 SCL1：7 位地址 ES7210 0x40、ES8311 0x18，驱动传入左移值。MCLK40 BCLK39 WS38 DIN41 DOUT42 PA8。16 kHz、16 bit 双声道；预期 MCLK 4.096 MHz、BCLK 512 kHz。代码常开采样时钟，非低功耗方案。先小音量。MIC1/2 用于定位，交换后的第一路送 AFE，未启用 MIC3 硬件回声参考。
3. 按小智提示配 Wi-Fi、激活。BOOT 单击切换对话、长按进入配网。检查唤醒、连续对话、播放、打断、重连；按实际服务器分别测试 MQTT/WebSocket。天气取决于服务端智能体是否启用了实时天气工具；问指定城市和日期并核对工具调用，不把模型回答当作实时数据。
4. 说“你好小智”，看到 wake: armed 后在监听状态连续说话。独立定位任务读取 46.71 mm 双麦，VAD 有声且方向稳定才更新；唤醒词本身不转，按键不单独授权。播报及随后 350 ms 禁止跟随，电机动作后留 250 ms。默认 30 秒无稳定有效语音后需重新唤醒；对话仍由小智管理。断网不能保证进入监听。线阵有前后歧义。观察 follow 日志，左右反了用 BOT_SWAP，别用电机反向补偿麦序。
5. **默认 BOT_MOTOR 关闭。** 断开动力，勿强扭减速箱。用夹具测安全左、中、右三点 GPIO3 的 raw，避开硬限位，中心须在左右之间，各半程至少 80 码。首次可取 ±10°，BOT_TRAVEL 与测量角度一致。`idf.py menuconfig` 搜索 BOT_LEFT、BOT_CENTER、BOT_RIGHT、BOT_TRAVEL，保存后 `idf.py build flash monitor`。重跑 scripts/build.py 会重新生成配置，务必复查。先确认 calibrated=1 和 yaw 右正左负，再断电接机、限流、留急停，启用 BOT_MOTOR，BOT_PWM 从 20 开始。IN1=47 IN2=21，反向先断电再改 BOT_REVERSE。出现 LOCKED 排查后才重启。软件限位、250 ms 无进展、1.8 s 超时不替代物理保护。
6. BOT_LD：UART1 RX17 256000；BOT_R60：UART2 RX16 115200，接线前先核对 U5 电源极性；BOT_VOC_BAUD：UART0 RX44，确认波特率后仅打印原始数据。默认都关闭。未接入 BQ27220、触摸、雷达联动或 VOC 浓度换算。

## 3. 验证边界

Windows 主机已识别板型、逐项比对屏幕序列、通过下列纯 C 测试。框架 100 项测试未全过（37 项错误涉及临时文件权限或路径，2 项失败涉及旧板排序和重复 Flash 配置）。建议 Ubuntu 复跑 `python3 -m unittest discover -s scripts/tests -v`。本机无 idf.py，尚未验证交叉编译、定位静态库链接、时序、网络、音频或机械安全。

```bash
d=main/boards/deskbot-v2
gcc -std=c11 -Wall -Wextra -Werror -I "$d" scripts/check_deskbot.c "$d"/{track,ld2450,r60abd1}.c -lm -o /tmp/check-deskbot && /tmp/check-deskbot
```
