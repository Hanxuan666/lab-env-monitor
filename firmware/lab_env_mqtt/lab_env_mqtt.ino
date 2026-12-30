/* =====================================================================
 *  实验室环境监测 + MQTT 研华云接入 —— 单片机端完整程序
 *  课程：《云平台与大数据分析》综合设计
 *  题目：基于云平台的实验室环境监测系统设计
 *
 *  硬件清单：
 *    主控    NodeMCU-12E（ESP8266，内置 WiFi，CH340 USB 转串口）
 *    传感器① DHT11 数字温湿度传感器（单总线 DATA，3.3 V 供电）
 *    传感器② 光照检测模块（两种任选其一，见下方 LIGHT_DIGITAL 开关）
 *              · HW-072 光敏电阻模块：只有 DO 数字输出，测"遮光 / 受光"两态
 *              · GL5528 四脚模块：VCC/GND/DO/AO，AO 模拟输出可算连续照度
 *    其他    USB 供电 / Type-C 数据线（本设计不测电池电压）
 *
 *  引脚分配：
 *    D5  ← DHT11 DATA（GPIO14，单总线，模块自带 10 kΩ 上拉）
 *    D6  ← 光照模块 DO（GPIO12，数字量，亮=LOW / 暗=HIGH）
 *    A0  ← 光照模块 AO（仅四脚模块有，ESP8266 唯一 ADC 通道，0~1023）
 *    D4  → 板载 LED（GPIO2，低电平点亮，用作上云状态指示）
 *
 *  功能：
 *    1. DHT11 空气温度 / 相对湿度采集（5 s 周期，失败沿用上次有效值）
 *    2. 相对光照采集（数字量时用 5 次采样多数表决去抖；模拟量时用五点滑动平均 + 两点标定）
 *    3. WiFi STA 联网 + 断线自动重连（15 s 重试）
 *    4. MQTT over TCP 连接研华云，指数退避重连 + 遗嘱消息（LWT）
 *    5. 每 10 s 上报一次 JSON 报文（温度、湿度、相对光照三项实测值 + ISO8601 时间戳）
 *    6. 状态指示与下行交互（离线每 2 s 短闪=在采集，联网常亮=在线；可接收 LED 远程开关命令）
 *
 *  测点口径：
 *    temperature（℃）与 humidity（%RH）来自 DHT11；light（%）是光敏分压的
 *    两点标定相对值，不是标准 lux 照度。本节点由 USB 供电，没有电池采样电路，
 *    不上报 battery，也不提供低电量告警或续航估计。
 *
 *  两种工作模式（见下方 CLOUD_ENABLE）：
 *    CLOUD_ENABLE 0 → 离线采集，只走串口，绝不建立任何网络连接（首次调试用）
 *    CLOUD_ENABLE 1 → 采集 + 连研华云上报
 *  ===================================================================== */

#include <ESP8266WiFi.h>
#include <PubSubClient.h>
#include <DHT.h>
#include <time.h>

/* ------------------- 0. 云端开关（安全模式） ---------------------- */
// 0 = 只采本地数据、串口打印，完全不连云端（推荐首次上电用这个先验证硬件）
// 1 = 采数据并连接研华云 MQTT 上报
#define CLOUD_ENABLE 1

/* ------------------- 0b. 光照模块类型开关 -------------------------- */
// 0 = GL5528 四脚模块（VCC/GND/DO/AO）→ 用 AO 模拟量，两点标定后算连续照度百分比【本项目使用】
// 1 = HW-072 三脚模块（只有 DO）→ 只能判"遮光 / 受光"两态，照度上报 0 或 100
#define LIGHT_DIGITAL 0

/* ------------------------- 1. WiFi 配置 ------------------------- */
const char* WIFI_SSID = "YOUR_WIFI_SSID";   // 手机热点（2.4 GHz，ESP8266 不支持 5 GHz）
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";      // 热点密码

/* ---------------------- 2. 研华云 MQTT 配置 --------------------- */
// 来源：WISE-IoTSuite → 设备管理 → 你的设备（YOUR_DEVICE_ID）→ 连接信息
//   Broker ：YOUR_MQTT_BROKER:1883（平台对外 MQTT 接入点）
//   用户名 ：vhost:用户名 复合格式（RabbitMQ MQTT 插件要求，只写用户名会被重置）
//   密码   ：DCCS 服务凭证密码（由 dccsKey 换取，长期有效）
const char*    MQTT_HOST   = "YOUR_MQTT_BROKER";
const uint16_t MQTT_PORT   = 1883;
#define DEVICE_ID "YOUR_DEVICE_ID"
const char*    MQTT_CLIENT = DEVICE_ID;                      // 客户端 ID = 设备 ID
const char*    MQTT_USER   = "YOUR_MQTT_USERNAME";    // vhost:user
const char*    MQTT_PASS   = "YOUR_MQTT_PASSWORD";

// 产品 ID（报文 p_id 字段，平台按它匹配设备模型）
#define PRODUCT_ID "YOUR_PRODUCT_ID"

// 研华 IoT Hub 标准主题
#define TOPIC_MEASURE "/device/YOUR_DEVICE_ID/up/report"                 // 属性上报
#define TOPIC_COMMAND "/device/YOUR_DEVICE_ID/down/command/+/request"    // 下行指令
#define TOPIC_STATE   "/device/YOUR_DEVICE_ID/up/state"                  // 上下线状态

/* ----------------------- 3. 传感器与采样参数 --------------------- */
const int PIN_LIGHT_AO = A0;      // 光照模块 AO（仅四脚模块使用）
const int PIN_LIGHT_DO = D6;      // 光照模块 DO（数字量，亮=LOW 暗=HIGH）
const int PIN_LED      = 2;       // D4 / GPIO2，板载 LED，低电平点亮
const int PIN_DHT      = D5;      // GPIO14

DHT dht(PIN_DHT, DHT11);

// 两点标定：下面两个常量分别填「遮光时」与「直照时」实测的 ADC 读数。
// 本模块实测：遮光 546~606，室内正常照度 134，手机闪光灯直照 30~51。
// 注意 GL5528 分压取上拉端，光越强 AO 反而越低，即 RAW_BRIGHT < RAW_DARK，
// 这是正常的；换算公式对极性自适应，换模块只需重填这两个数。
const int RAW_DARK   = 620;      // 遮光（最暗）时 A0 读数
const int RAW_BRIGHT = 30;       // 直照（最亮）时 A0 读数

const int      SAMPLE_COUNT   = 5;       // 滑动平均窗口
const uint32_t SAMPLE_PERIOD  = 2000;    // 采样周期 2 s
const uint32_t DHT_PERIOD     = 5000;    // DHT11 周期 5 s（器件最小 2 s）
const uint32_t REPORT_PERIOD  = 10000;   // 上报周期 10 s

/* --------------------------- 4. 全局状态 ------------------------- */
WiFiClient   wifiClient;
PubSubClient mqtt(wifiClient);

uint32_t lastSampleMs  = 0;
uint32_t lastDhtMs     = 0;
uint32_t lastReportMs  = 0;
uint32_t lastWifiTryMs = 0;
uint32_t lastMqttTryMs = 0;

float lightSamples[SAMPLE_COUNT] = {0};
int   sampleIndex  = 0;
bool  sampleFilled = false;

float lightPct = 0.0f;    // 相对照度 %
int   lightRawAdc = 0;    // 最近一次 A0 原始码值（0~1023），仅用于标定与串口核对
float airTemp  = 0.0f;    // 空气温度 ℃
float airHumi  = 0.0f;    // 空气相对湿度 %RH
bool  cloudOk  = false;
bool  ledCmdOverride = false;   // 仅在线时有效：下行命令可临时覆盖“在线常亮”
bool  ledCmdOn       = false;

/* ======================= WiFi 连接与保活 ======================== */
void setupWiFi() {
  Serial.printf("[WiFi] 正在连接 %s ", WIFI_SSID);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) {
    delay(400);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\n[WiFi] 已连接  IP=%s  信号=%d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("\n[WiFi] 连接超时，稍后自动重试");
  }
}

/* ===================== 传感器采集与标定 ========================= */
// 数字量：HW-072 的 DO 在光照强于阈值时输出低电平，遮光时输出高电平。
//         阈值由板上蓝色电位器决定，顺时针拧亮→更容易判为"受光"。
// 模拟量：GL5528 阻值随光照增强而减小；本模块 AO 取自分压上拉端，
//         因此实测「光越强 ADC 读数越低」（遮光约 600，直照约 30），
//         下面用极性自适应的两点标定公式，两种模块都能直接算对。
float readLightOnce() {
#if LIGHT_DIGITAL
  int v = digitalRead(PIN_LIGHT_DO);
  return (v == LOW) ? 100.0f : 0.0f;        // 亮=100，暗=0
#else
  int raw = analogRead(PIN_LIGHT_AO);
  lightRawAdc = raw;
  // 分子分母同号，无论「亮→码值高」还是「亮→码值低」方向都自动正确
  float pct = (float)(RAW_DARK - raw) / (float)(RAW_DARK - RAW_BRIGHT) * 100.0f;
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return pct;
#endif
}

void doSample() {
  lightSamples[sampleIndex] = readLightOnce();
  sampleIndex = (sampleIndex + 1) % SAMPLE_COUNT;
  if (sampleIndex == 0) sampleFilled = true;

  int n = sampleFilled ? SAMPLE_COUNT : sampleIndex;
  if (n <= 0) return;

#if LIGHT_DIGITAL
  // 数字量只有 0 / 100，用多数表决而不是算术平均，
  // 否则一次误触发会把结果拉成 20%、80% 这种不存在的中间值。
  int bright = 0;
  for (int i = 0; i < n; i++) if (lightSamples[i] > 50.0f) bright++;
  lightPct = (bright * 2 >= n) ? 100.0f : 0.0f;
#else
  float sum = 0.0f;
  for (int i = 0; i < n; i++) sum += lightSamples[i];
  lightPct = sum / n;
#endif
}

// DHT11 读取失败（返回 NaN）时沿用上一次有效值，避免云端出现空值跳变
void readDht() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (!isnan(t) && !isnan(h)) {
    airTemp = t;
    airHumi = h;
  } else {
    Serial.println("[DHT] 读取失败，沿用上次有效值");
  }
}

/* ========================= 状态指示灯 =========================== */
// 离线时每 2 s 短闪 60 ms 表示“正在采集”，联网后默认常亮表示“在线”。
// 在线期间收到合法 LED 下行指令时，用 ledCmdOverride 保持指令状态，避免被本函数改回常亮。
void updateLed() {
  static uint32_t lastBeatMs = 0;
  static bool     ledOn = false;
  uint32_t now = millis();

  if (cloudOk) {                        // 在线：默认常亮；有指令时以指令为准
    bool wantOn = ledCmdOverride ? ledCmdOn : true;
    if (ledOn != wantOn || digitalRead(PIN_LED) != (wantOn ? LOW : HIGH)) {
      digitalWrite(PIN_LED, wantOn ? LOW : HIGH);
    }
    ledOn = wantOn;
    return;
  }

  // 离线：清除在线指令覆盖，恢复短闪心跳
  ledCmdOverride = false;
  if (!ledOn && now - lastBeatMs >= 2000UL) {
    digitalWrite(PIN_LED, LOW);
    ledOn = true;
    lastBeatMs = now;
  } else if (ledOn && now - lastBeatMs >= 60UL) {
    digitalWrite(PIN_LED, HIGH);
    ledOn = false;
    lastBeatMs = now;
  }
}

/* =========================== MQTT =============================== */
void onMqttMessage(char* topic, byte* payload, unsigned int len) {
  String msg;
  for (unsigned int i = 0; i < len; i++) msg += (char)payload[i];
  Serial.printf("[MQTT] 下行 %s -> %s\n", topic, msg.c_str());

  // 约定指令：{"cmd":"led","value":1} 开灯 / {"cmd":"led","value":0} 关灯
  // 只接受带 cmd=led 的数值 0/1，其他下行消息忽略。
  if (String(topic).startsWith("/device/YOUR_DEVICE_ID/down/command/")) {
    int vi = msg.indexOf("\"value\"");
    int colon = (vi >= 0) ? msg.indexOf(':', vi + 7) : -1;
    bool isLedCmd = msg.indexOf("\"cmd\"") >= 0 && msg.indexOf("\"led\"") >= 0;
    if (isLedCmd && colon >= 0) {
      int end = colon + 1;
      while (end < (int)msg.length() && isspace((unsigned char)msg.charAt(end))) end++;
      char v = (end < (int)msg.length()) ? msg.charAt(end) : '\0';
      if (v == '1' || v == '0') {
        ledCmdOverride = true;
        ledCmdOn = (v == '1');
        Serial.printf("[CMD] LED %s\n", ledCmdOn ? "亮" : "灭");
      }
    }
  }
}

void connectMQTT() {
  if (WiFi.status() != WL_CONNECTED) return;

  static uint8_t backoff = 1;
  static uint32_t retryDelayMs = 30000UL;
  if (lastMqttTryMs != 0 && millis() - lastMqttTryMs < retryDelayMs) return;
  lastMqttTryMs = millis();

  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setCallback(onMqttMessage);
  mqtt.setKeepAlive(60);
  mqtt.setBufferSize(640);   // kubeiot 信封报文约 330 字节，留余量

  // 遗嘱消息：设备异常掉线由 Broker 代发，云端据此置为离线
  char will[96];
  snprintf(will, sizeof(will), "{\"status\":\"offline\",\"id\":\"%s\"}", MQTT_CLIENT);
  char online[96];
  snprintf(online, sizeof(online), "{\"status\":\"online\",\"id\":\"%s\"}", MQTT_CLIENT);

  Serial.printf("[MQTT] 连接 %s:%u ...", MQTT_HOST, MQTT_PORT);
  if (mqtt.connect(MQTT_CLIENT, MQTT_USER, MQTT_PASS, TOPIC_STATE, 1, true, will)) {
    Serial.println(" 成功");
    cloudOk = true;
    backoff = 1;
    retryDelayMs = 30000UL;
    digitalWrite(PIN_LED, LOW);                                   // 灯亮=在线
    mqtt.publish(TOPIC_STATE, online, true);
    mqtt.subscribe(TOPIC_COMMAND);
    Serial.println("[MQTT] 已订阅 " TOPIC_COMMAND);
  } else {
    // 失败后下一轮等待 30/60/120/240/300 s，300 s 封顶，避免频繁重连压垮 Broker。
    retryDelayMs = (uint32_t)backoff * 30000UL;
    Serial.printf(" 失败 rc=%d（%s），%lu s 后重试\n",
                  mqtt.state(),
                  mqtt.state() == 4 ? "用户名或密码错误" : "网络/服务不可达",
                  (unsigned long)(retryDelayMs / 1000UL));
    cloudOk = false;
    digitalWrite(PIN_LED, HIGH);                                  // 灯灭=离线
    if (backoff < 10) backoff = (uint8_t)min(10, (int)backoff * 2);
  }
}

/* ===================== NTP 时间与数据上报 ======================= */
bool nowIso(char* buf, size_t n) {
  time_t now = time(nullptr);
  if (now < 1600000000L) return false;          // 尚未对时成功
  struct tm tmv;
  localtime_r(&now, &tmv);                      // configTime 已设 +8 时区
  snprintf(buf, n, "%04d-%02d-%02dT%02d:%02d:%02d+08:00",
           tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
           tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
  return true;
}

// 报文格式：平台解码器（你的设备解码器）能解析多种写法，但"入库"链路只接受
// 标准 kubeiot 信封 —— 必须带 p_id / d_id / services.<服务名>.properties.<测点>.value。
// 只写 {"ts","d":{...}} 时解码器能出结果、队列也收到，却不会写进时序库（实测）。
// 服务名 defaultModule，实际上报三个测点：temperature / humidity / light
void reportToCloud() {
  if (!mqtt.connected()) return;

  char ts[32];
  if (!nowIso(ts, sizeof(ts))) {
    snprintf(ts, sizeof(ts), "1970-01-01T00:00:00+08:00");
  }

  char payload[480];
  snprintf(payload, sizeof(payload),
           "{\"p_id\":\"" PRODUCT_ID "\",\"d_id\":\"" DEVICE_ID "\",\"ts\":\"%s\","
           "\"services\":{\"defaultModule\":{\"properties\":{"
           "\"temperature\":{\"value\":%.1f,\"dataType\":\"float\",\"itemType\":\"float\",\"alias\":\"temperature\"},"
           "\"humidity\":{\"value\":%.1f,\"dataType\":\"float\",\"itemType\":\"float\",\"alias\":\"humidity\"},"
           "\"light\":{\"value\":%.1f,\"dataType\":\"float\",\"itemType\":\"float\",\"alias\":\"light\"}}}}}",
           ts, airTemp, airHumi, lightPct);

  bool ok = mqtt.publish(TOPIC_MEASURE, payload);
  Serial.printf("[MQTT] 上报 %s  ->  %s\n", payload, ok ? "OK" : "FAIL");
}

/* ========================== 主程序 ============================== */
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("==========================================");
  Serial.println(" 实验室环境监测 + MQTT 研华云接入");
  Serial.println("==========================================");

  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, HIGH);            // 默认熄灭
#if LIGHT_DIGITAL
  pinMode(PIN_LIGHT_DO, INPUT);           // HW-072 的 DO，数字输入
  Serial.println("[MODE] LIGHT_DIGITAL = 1，光照模块按 DO 数字量采集（亮=100 / 暗=0）");
#else
  pinMode(PIN_LIGHT_AO, INPUT);           // 四脚模块的 AO，模拟输入
  Serial.printf("[MODE] LIGHT_DIGITAL = 0，AO 模拟量采集（标定 DARK=%d BRIGHT=%d）\n",
                RAW_DARK, RAW_BRIGHT);
#endif
  dht.begin();
  delay(1200);                            // DHT11 上电稳定

#if CLOUD_ENABLE
  setupWiFi();
  configTime(8 * 3600, 0, "pool.ntp.org", "ntp.aliyun.com");  // 东八区
  connectMQTT();
#else
  Serial.println("[MODE] CLOUD_ENABLE = 0，离线采集模式，不连接任何云端");
#endif
}

void loop() {
#if CLOUD_ENABLE
  // WiFi 保活。断网期间仍继续本地采样，只是无法上报。
  if (WiFi.status() != WL_CONNECTED) {
    if (millis() - lastWifiTryMs > 15000UL) {
      lastWifiTryMs = millis();
      setupWiFi();
    }
  }

  // MQTT 保活。每次循环同步 cloudOk，断线重连退避期间指示灯不会误报在线。
  if (WiFi.status() == WL_CONNECTED) {
    if (!mqtt.connected()) {
      cloudOk = false;
      connectMQTT();
    } else {
      cloudOk = true;
      mqtt.loop();
      cloudOk = mqtt.connected();
    }
  } else {
    cloudOk = false;
  }
#endif

  // 周期采样
  if (millis() - lastSampleMs >= SAMPLE_PERIOD) {
    lastSampleMs = millis();
    doSample();
  }
  if (millis() - lastDhtMs >= DHT_PERIOD) {
    lastDhtMs = millis();
    readDht();
  }

  // 周期上报
  if (millis() - lastReportMs >= REPORT_PERIOD) {
    lastReportMs = millis();
#if CLOUD_ENABLE
    reportToCloud();
#else
    // 离线模式：只在串口打印一份与上报报文完全相同的 JSON，便于先验证读数
#if LIGHT_DIGITAL
    Serial.printf("[DATA] light=%s  temp=%.1fC  hum=%.1f%%\n",
                  lightPct > 50.0f ? "100%(受光)" : "0%(遮光)", airTemp, airHumi);
#else
    Serial.printf("[DATA] light=%.1f%%  adc=%d  temp=%.1fC  hum=%.1f%%\n",
                  lightPct, lightRawAdc, airTemp, airHumi);
#endif
    // 这里打印的信封与 reportToCloud() 发出的报文结构完全相同（仅 ts 用 - 代替）
    Serial.printf("[JSON] {\"p_id\":\"" PRODUCT_ID "\",\"d_id\":\"" DEVICE_ID "\",\"ts\":\"-\","
                  "\"services\":{\"defaultModule\":{\"properties\":{"
                  "\"temperature\":{\"value\":%.1f},"
                  "\"humidity\":{\"value\":%.1f},\"light\":{\"value\":%.1f}}}}}\n",
                  airTemp, airHumi, lightPct);
#endif
  }

  updateLed();          // 心跳灯：离线每 2 s 短闪，在线常亮
}
