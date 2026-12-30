# 实验室环境监测系统

基于 NodeMCU（ESP8266）的实验室环境监测项目。项目主页：https://hanxuan666.github.io/lab-env-monitor/采集空气温度、相对湿度和相对光照，经 Wi-Fi 与 MQTT 上报到研华 WISE-IoT 云平台，在看板上显示实时值、历史曲线和三维场景标签。

![系统架构](docs/images/architecture.png)

## 它测什么

温度和相对湿度来自 DHT11。光照来自 GL5528 光敏模块，经 A0 采样、五点滑动平均和两点标定，换算成 0 到 100 的相对百分比。

这个光照值不是标准照度，不能当作 lux 使用。项目由 USB 供电，不测电池电压，也没有低电量告警。

## 硬件

主控是 NodeMCU-12E（ESP8266）。DHT11 的 DATA 接 D5，GL5528 模块的 AO 接 A0，板载 D4 LED 用作联网状态指示。传感器使用 3.3 V 供电，开发板由 USB 供电。

![实物照片](docs/images/hardware.jpg)

## 固件怎么跑

固件在 firmware/lab_env_mqtt/lab_env_mqtt.ino，使用 Arduino IDE 打开。

先安装 ESP8266 开发板支持包，以及 DHT sensor library 和 PubSubClient 两个库。开发板选择 NodeMCU 1.0 (ESP-12E Module)，串口波特率 115200。

第一次调试建议把 CLOUD_ENABLE 改成 0，只看串口读数，确认传感器接线和数值正常。再改回 1，填入自己的 Wi-Fi 与 MQTT 配置后烧录。

代码里的 YOUR_WIFI_SSID、YOUR_WIFI_PASSWORD、YOUR_MQTT_BROKER、YOUR_DEVICE_ID、YOUR_PRODUCT_ID、YOUR_MQTT_USERNAME 和 YOUR_MQTT_PASSWORD 都只是占位符，必须换成你自己的值。真实密码不要提交到 GitHub。

## 数据链路

DHT11 每 5 秒读取一次，失败时沿用上一次有效值。光照每 2 秒采样一次，用最近 5 个样本做滑动平均。联网后每 10 秒通过 MQTT 上报一次 temperature、humidity 和 light，云端解码入库后供看板和三维场景读取。

![云端看板](docs/images/dashboard.png)

## 已知局限

DHT11 精度有限，适合教学演示，不适合精密测量。相对光照只反映当前模块和当前标定下的明暗变化，换模块或换环境后需要重新标定。当前 MQTT 使用明文 1883 端口，正式部署应改用 TLS，并轮换实验期间使用过的凭证。

## 目录

firmware 放固件源码。docs/images 放架构图、看板截图和实物照片。
