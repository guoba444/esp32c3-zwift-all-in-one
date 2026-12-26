/*
  ESP32-C3 Zwift 全能设备 — v13（BOOT 键转向方向可反转）
  ────────────────────────────────────────────
  ▸ CPS (0x1818)      : 标准瞬时功率（支持定时自动变功率程序）
  ▸ CSC (0x1816)      : 标准踏频
  ▸ HR  (0x180D)      : 心率，储备心率 + 目标低通 + 指数逼近(tanh 软限速) + 平滑 HRV
  ▸ Sterzo Steering   : 完整握手 0x10/0x11/0x12/0x13 + 主动挑战重试（已验证，未改动）
  ▸ WiFi AP + Web     : 配置 + 实时状态 + 转向按钮/滑杆 + 场景预设 + 自动功率
  ▸ BOOT 按键         : 双模式（双击切换），GPIO9，ESP32-C3
  ▸ LED1 (D4/GPIO12)  : BLE 连接状态（未连接常亮 / 已连接慢闪 / 切换快闪）
  ▸ LED2 (D5/GPIO13)  : BOOT 键模式（功率=灭 / 转向=常亮 / 切换快闪）

  v10 —— BOOT 键复用转向（双击切模式，长按减功率不受限）：
    双击（快速按两下）：切换「功率模式 / 转向模式」（LED 快闪提示，网页同步显示）
    [功率模式] 短按 +20W（延迟约 0.22s 确认非双击），长按每秒 -10W 可一直按住
    [转向模式] 默认(btnSteerRev=true) 短按 右转一档，长按 左转连续（每档 steerStep，限制 ±steerLimit）
               网页勾选/取消「BOOT 键转向反转」可切换方向；网页左右转按钮不受影响
               回正：网页「回正」按钮，或开启「松开自动回正」
    长按不参与双击判定，可无限长按减功率，绝不会误切模式。

  v9→v10：切换触发由「超长按 3s」改为「双击」，解除与长按减功率的冲突。
  v10→v11：双击窗口 300ms→220ms（单击确认更快），短按加功率 10W→20W（长按 -10W 不变）。
  v11→v12：心率曲线平滑（目标低通 + 指数逼近 + tanh 软限速 + 平滑 HRV，去除折角与预设尖峰），
           LED2(D5/GPIO13) 用作 BOOT 键模式指示灯。
  v12→v13：BOOT 键转向默认反转（短按右转/长按左转），网页加「BOOT 键转向反转」开关可切换，
           仅作用于按键，不影响网页左右转按钮；网页按键帮助随反转状态动态显示。
  v8 保留：定时自动变功率（4 模式）+ 爬坡/场景一键预设。

  烧录设置（务必）：Flash Size = 4MB，Partition Scheme = Default 4MB with spiffs，
  Erase All Flash Before Sketch Upload = Enabled。
*/

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <esp_system.h>
#include <math.h>

// ---------- BLE UUID : 标准服务 ----------
#define POWER_SERVICE_UUID        "00001818-0000-1000-8000-00805f9b34fb"
#define POWER_MEASUREMENT_UUID    "00002a63-0000-1000-8000-00805f9b34fb"
#define POWER_FEATURE_UUID        "00002a65-0000-1000-8000-00805f9b34fb"
#define POWER_LOCATION_UUID       "00002a5d-0000-1000-8000-00805f9b34fb"

#define HEART_RATE_SERVICE_UUID   "0000180d-0000-1000-8000-00805f9b34fb"
#define HEART_RATE_MEASURE_UUID   "00002a37-0000-1000-8000-00805f9b34fb"

#define CSC_SERVICE_UUID          "00001816-0000-1000-8000-00805f9b34fb"
#define CSC_MEASUREMENT_UUID      "00002a5b-0000-1000-8000-00805f9b34fb"
#define CSC_FEATURE_UUID          "00002a5c-0000-1000-8000-00805f9b34fb"

// ---------- BLE UUID : Sterzo 转向 ----------
#define STERZO_SERVICE_UUID       "347b0001-7635-408b-8918-8ff3949ce592"
#define STERZO_CHAR14_UUID        "347b0014-7635-408b-8918-8ff3949ce592"
#define STERZO_MEASUREMENT_UUID   "347b0030-7635-408b-8918-8ff3949ce592"
#define STERZO_CONTROL_UUID       "347b0031-7635-408b-8918-8ff3949ce592"
#define STERZO_CHALLENGE_UUID     "347b0032-7635-408b-8918-8ff3949ce592"

// ---------- 硬件引脚 ----------
const int BTN_PIN  = 9;     // ESP32-C3 BOOT 键 = GPIO9
const int LED_PIN  = 12;    // D4 = GPIO12，高电平点亮（BLE 连接状态）
const int LED2_PIN = 13;    // D5 = GPIO13，高电平点亮（BOOT 键模式指示）

// ---------- 按键参数 ----------
const long LONG_PRESS_MS        = 1000;
const long REPEAT_INTERVAL_MS   = 300;
const long DOUBLE_CLICK_MS      = 220;    // 双击判定窗口（两次短按间隔上限，也是单击确认延迟）
const long STEER_SHORT_MS       = 400;    // 转向模式：短按上限(<400ms=左转一档)
const long STEER_REPEAT_MS      = 250;    // 转向模式：长按右转连发间隔
const int  STEP_WATT_UP         = 20;     // 短按加功率步进
const int  STEP_WATT            = 10;     // 长按减功率步进
const unsigned long DEBOUNCE_MS = 30;
int  bootMode                   = 0;      // 0=功率模式 1=转向模式（双击或网页切换，自动保存）
unsigned long modeLedUntilMs    = 0;      // 切换模式后 LED 快闪提示截止时刻

// ---------- 心率参数（可网页设置） ----------
int   hrMin          = 90;
int   hrMax          = 190;
int   hrPowerLow     = 100;
int   hrPowerHigh    = 300;
float hrRisePerSec   = 3.0f;
float hrFallPerSec   = 1.5f;
int   hrLagSec       = 12;
int   hrJitter       = 1;
static const int HR_BUF_SIZE = 60;
int16_t hrBuf[HR_BUF_SIZE];
int     hrBufHead     = 0;
float   currentHR     = 100.0f;   // 平滑后的心率基线（不含抖动）
float   hrTargetSmooth = 0.0f;    // 平滑后的目标心率（滤掉功率阶跃）
float   hrHrv         = 0.0f;    // 平滑 HRV 微波动（不累积进基线）
const float HR_TAU_RISE   = 6.0f; // 上升时间常数(秒)：快
const float HR_TAU_FALL   = 12.0f;// 恢复时间常数(秒)：慢
const float HR_TARGET_TAU = 3.5f; // 目标低通时间常数(秒)：滤掉功率硬跳

// ---------- 全局运行参数（可网页设置） ----------
int  baseP            = 100;
int  cad              = 80;
int  fluct            = 20;
int  cadJitter        = 0;
bool heartRateEnabled = true;

// ---------- 定时自动变功率程序 ----------
// 模式: 0=关闭 1=正弦周期 2=阶梯爬升循环 3=随机漫游
int           autoPwrMode   = 0;
int           autoPwrMin    = 120;
int           autoPwrMax    = 260;
int           autoPwrPeriod = 60;    // 秒：正弦一周期 / 每档时长 / 随机切换间隔
int           autoPwrSteps  = 5;     // 阶梯档数 2~8
unsigned long autoPwrStartMs = 0;
unsigned long autoRandSlot   = 0;
int           autoRandTarget = 120;

// ---------- 转向参数（可网页设置） ----------
float steeringAngle = 0.0f;
float steerStep     = 10.0f;
float steerLimit    = 35.0f;
bool  autoCenter    = false;
int   autoDelaySec  = 2;
float autoStep      = 5.0f;
bool  btnSteerRev   = true;   // BOOT 键转向反转：true=短按右转/长按左转（默认），false=相反
unsigned long lastSteerCmdMs = 0;

volatile bool sterzoAuthOK  = false;
volatile bool ind32On       = false;
volatile bool ntf30On       = false;
unsigned long lastChallengeMs = 0;

// ---------- 跨任务共享状态 ----------
volatile bool bleConnected = false;
volatile bool sendNow      = false;

// ---------- BLE 句柄 ----------
BLECharacteristic *pPowerChar         = nullptr;
BLECharacteristic *pHRChar            = nullptr;
BLECharacteristic *pCSCChar           = nullptr;
BLECharacteristic *pSterzoChar14      = nullptr;
BLECharacteristic *pSterzoMeasurement = nullptr;
BLECharacteristic *pSterzoControl     = nullptr;
BLECharacteristic *pSterzoChallenge   = nullptr;
BLE2902            *p2902Char30       = nullptr;
BLE2902            *p2902Char32       = nullptr;

// ---------- CSC 曲柄状态 ----------
uint16_t crankRevs          = 0;
uint16_t lastCrankEventTime = 0;
uint32_t lastCrankMs        = 0;

// ---------- 缓存 ----------
int lastSentPower = 0;

Preferences pref;
WebServer    server(80);

// ============================================================
// 参数持久化
// ============================================================
void saveParams() {
  pref.begin("pm", false);
  pref.putInt("bp",    baseP);
  pref.putInt("cd",    cad);
  pref.putInt("fl",    fluct);
  pref.putBool("hren", heartRateEnabled);
  pref.putInt("cj",    cadJitter);
  // 心率
  pref.putInt("hrmin", hrMin);
  pref.putInt("hrmax", hrMax);
  pref.putInt("hplo",  hrPowerLow);
  pref.putInt("hphi",  hrPowerHigh);
  pref.putFloat("hrup", hrRisePerSec);
  pref.putFloat("hrdn", hrFallPerSec);
  pref.putInt("hrlag", hrLagSec);
  pref.putInt("hrjit", hrJitter);
  // 转向
  pref.putFloat("sstp", steerStep);
  pref.putFloat("slim", steerLimit);
  pref.putBool("acen", autoCenter);
  pref.putInt("acdl",  autoDelaySec);
  pref.putFloat("acst", autoStep);
  pref.putBool("brev", btnSteerRev);
  // 自动功率
  pref.putInt("apmd",  autoPwrMode);
  pref.putInt("apmin", autoPwrMin);
  pref.putInt("apmax", autoPwrMax);
  pref.putInt("aprd",  autoPwrPeriod);
  pref.putInt("apst",  autoPwrSteps);
  pref.putInt("bmode", bootMode);
  pref.end();
}

void loadParams() {
  pref.begin("pm", true);
  baseP            = pref.getInt("bp",   100);
  cad              = pref.getInt("cd",   80);
  fluct            = pref.getInt("fl",   20);
  heartRateEnabled = pref.getBool("hren", true);
  cadJitter        = pref.getInt("cj",   0);
  hrMin            = pref.getInt("hrmin", 90);
  hrMax            = pref.getInt("hrmax", 190);
  hrPowerLow       = pref.getInt("hplo",  100);
  hrPowerHigh      = pref.getInt("hphi",  300);
  hrRisePerSec     = pref.getFloat("hrup", 3.0f);
  hrFallPerSec     = pref.getFloat("hrdn", 1.5f);
  hrLagSec         = pref.getInt("hrlag", 12);
  hrJitter         = pref.getInt("hrjit", 1);
  steerStep        = pref.getFloat("sstp", 10.0f);
  steerLimit       = pref.getFloat("slim", 35.0f);
  autoCenter       = pref.getBool("acen", false);
  autoDelaySec     = pref.getInt("acdl",  2);
  autoStep         = pref.getFloat("acst", 5.0f);
  btnSteerRev      = pref.getBool("brev", true);
  autoPwrMode      = pref.getInt("apmd",  0);
  autoPwrMin       = pref.getInt("apmin", 120);
  autoPwrMax       = pref.getInt("apmax", 260);
  autoPwrPeriod    = pref.getInt("aprd",  60);
  autoPwrSteps     = pref.getInt("apst",  5);
  bootMode         = pref.getInt("bmode", 0);
  pref.end();

  // 合法性兜底
  if (hrMax <= hrMin + 5) hrMax = hrMin + 5;
  if (hrPowerHigh <= hrPowerLow) hrPowerHigh = hrPowerLow + 10;
  if (hrLagSec < 0) hrLagSec = 0;
  if (hrLagSec > HR_BUF_SIZE - 1) hrLagSec = HR_BUF_SIZE - 1;
  if (steerStep < 1) steerStep = 1;
  if (steerLimit < 5) steerLimit = 5;
  autoPwrMode   = constrain(autoPwrMode, 0, 3);
  bootMode      = constrain(bootMode, 0, 1);
  autoPwrPeriod = constrain(autoPwrPeriod, 2, 3600);
  autoPwrSteps  = constrain(autoPwrSteps, 2, 8);
  if (autoPwrMax <= autoPwrMin) autoPwrMax = autoPwrMin + 10;
}

void resetParams() {
  pref.begin("pm", false);
  pref.clear();
  pref.end();
  ESP.restart();
}

// ============================================================
// LED
// ============================================================
void setLedState(bool on) {
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}
void setLed2State(bool on) {
  digitalWrite(LED2_PIN, on ? HIGH : LOW);
}

// ============================================================
// 定时自动变功率：计算当前"有效基础功率"
// ============================================================
int effectiveBaseP() {
  if (autoPwrMode == 0) return baseP;

  float t = (millis() - autoPwrStartMs) / 1000.0f;
  float period = (float)autoPwrPeriod;
  int   lo = autoPwrMin, hi = autoPwrMax;
  int   span = max(hi - lo, 1);
  float p = (float)baseP;

  if (autoPwrMode == 1) {
    // 正弦周期：在 lo~hi 之间平滑往复
    float mid = (lo + hi) / 2.0f;
    float amp = span / 2.0f;
    p = mid + amp * sinf(2.0f * PI * t / period);
  } else if (autoPwrMode == 2) {
    // 阶梯爬升循环：每 period 秒升一档，到顶后从头循环
    int steps = constrain(autoPwrSteps, 2, 8);
    int idx = ((int)(t / period)) % steps;
    p = lo + (float)span * idx / (float)(steps - 1);
  } else if (autoPwrMode == 3) {
    // 随机漫游：每 period 秒随机换一个目标功率
    unsigned long slot = (unsigned long)(t / period);
    if (slot != autoRandSlot) {
      autoRandSlot = slot;
      autoRandTarget = random(lo, hi + 1);
    }
    p = (float)autoRandTarget;
  }
  return constrain((int)roundf(p), 0, 1000);
}

// ============================================================
// 心率：储备心率映射 + 非对称速率 + 可调滞后
// ============================================================
float mapPowerToHR(int p) {
  float spanP = (float)max(hrPowerHigh - hrPowerLow, 1);
  float frac  = ((float)p - (float)hrPowerLow) / spanP;
  frac = constrain(frac, 0.0f, 1.0f);
  return (float)hrMin + frac * (float)(hrMax - hrMin);
}

void updateHeartRate() {
  int lag = constrain(hrLagSec, 0, HR_BUF_SIZE - 1);
  int idx = (hrBufHead - lag + HR_BUF_SIZE) % HR_BUF_SIZE;
  float target = mapPowerToHR(hrBuf[idx]);

  // 1) 目标心率一阶低通：功率阶跃/预设切换不再产生突变尖峰
  float aT = 1.0f - expf(-1.0f / HR_TARGET_TAU);
  hrTargetSmooth += (target - hrTargetSmooth) * aT;

  // 2) 心率指数逼近 + 软限速(tanh)：越接近目标越慢，曲线圆润无折角
  float error = hrTargetSmooth - currentHR;
  float tau   = (error >= 0) ? HR_TAU_RISE : HR_TAU_FALL;   // 上升快、恢复慢
  float alpha = 1.0f - expf(-1.0f / tau);
  float desired = error * alpha;                            // 指数步长
  float maxStep = (error >= 0) ? hrRisePerSec : hrFallPerSec;
  float step = maxStep * tanhf(desired / maxStep);           // 平滑饱和到速率上限
  currentHR += step;
  currentHR = constrain(currentHR, (float)hrMin, (float)hrMax);

  // 3) 平滑 HRV 微波动（呼吸性起伏），不累积进基线，避免随机游走锯齿
  if (hrJitter > 0) {
    hrHrv = hrHrv * 0.85f + (float)random(-hrJitter, hrJitter + 1) * 0.20f;
    hrHrv = constrain(hrHrv, -(float)hrJitter, (float)hrJitter);
  } else {
    hrHrv = 0.0f;
  }

  // 记录当前"有效功率"供滞后读取（自动功率时被程序接管）
  hrBuf[hrBufHead] = (int16_t)effectiveBaseP();
  hrBufHead = (hrBufHead + 1) % HR_BUF_SIZE;
}

// 对外广播/显示的心率（含平滑 HRV）
int displayHR() {
  return (int)round(constrain(currentHR + hrHrv, (float)hrMin, (float)hrMax));
}

// ============================================================
// 功率 / 踏频生成
// ============================================================
int computePower() {
  int pwr = effectiveBaseP();
  if (fluct > 0) pwr += random(-fluct, fluct + 1);
  return constrain(pwr, 0, 1000);
}

int computeCadence() {
  int c = cad;
  if (cadJitter > 0) c += random(-cadJitter, cadJitter + 1);
  return constrain(c, 0, 200);
}

// ============================================================
// BLE 通知
// ============================================================
void sendPowerNotify() {
  if (!bleConnected || pPowerChar == nullptr) return;
  lastSentPower = computePower();
  uint8_t data[4];
  data[0] = 0x00;
  data[1] = 0x00;
  data[2] = (uint8_t)(lastSentPower & 0xFF);
  data[3] = (uint8_t)((lastSentPower >> 8) & 0xFF);
  pPowerChar->setValue(data, 4);
  pPowerChar->notify();
}

void sendHRNotify() {
  if (!bleConnected || !heartRateEnabled || pHRChar == nullptr) return;
  uint8_t data[2];
  data[0] = 0x00;
  data[1] = (uint8_t)displayHR();
  pHRChar->setValue(data, 2);
  pHRChar->notify();
}

void sendCSCNotify() {
  if (!bleConnected || pCSCChar == nullptr) return;
  uint8_t data[5];
  data[0] = 0x02;
  data[1] = (uint8_t)(crankRevs & 0xFF);
  data[2] = (uint8_t)((crankRevs >> 8) & 0xFF);
  data[3] = (uint8_t)(lastCrankEventTime & 0xFF);
  data[4] = (uint8_t)((lastCrankEventTime >> 8) & 0xFF);
  pCSCChar->setValue(data, 5);
  pCSCChar->notify();
}

void sendSterzoAngle() {
  if (!bleConnected || pSterzoMeasurement == nullptr) return;
  pSterzoMeasurement->setValue((uint8_t*)&steeringAngle, 4);
  pSterzoMeasurement->notify();
}

// ============================================================
// 曲柄事件（CSC 踏频）
// ============================================================
void checkCrank() {
  int c = computeCadence();
  if (c <= 0 || !bleConnected) return;
  unsigned long now = millis();
  if (lastCrankMs == 0) { lastCrankMs = now; return; }
  float periodMs = 60000.0f / c;
  if (now - lastCrankMs >= (unsigned long)periodMs) {
    lastCrankMs = now;
    crankRevs++;
    lastCrankEventTime += (uint16_t)(1024.0f * 60.0f / c);
    sendCSCNotify();
  }
}

// ============================================================
// Sterzo 握手哈希（保持不变，已验证）
// ============================================================
static uint32_t rotate_left32(uint32_t value, uint32_t count) {
  const uint32_t mask = 31;
  count &= mask;
  return (value << count) | (value >> ((32 - count) & mask));
}

static uint32_t sterzoHashed(uint32_t seed) {
  uint32_t ret = (seed + 0x16fa5717u);
  uint64_t rax = (uint64_t)seed * 0xba2e8ba3ULL;
  uint64_t eax = (rax >> 35) * 0xbULL;
  uint64_t ecx = (uint64_t)seed - eax;
  uint32_t edx = rotate_left32(seed, (uint32_t)(ecx & 0x0F));
  ret ^= edx;
  return ret;
}

// ============================================================
// Sterzo Control Point (0x0031) 回调：完整握手状态机
// ============================================================
class SterzoControlCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* pCharacteristic) override {
    auto v = pCharacteristic->getValue();
    size_t len = v.length();
    Serial.printf("[Sterzo] onWrite len=%u bytes:", (unsigned)len);
    uint8_t b[32];
    for (size_t i = 0; i < len && i < sizeof(b); i++) {
      b[i] = (uint8_t)v[i];
      Serial.printf(" %02X", b[i]);
    }
    Serial.println();
    if (len < 2 || b[0] != 0x03) return;
    uint8_t sub = b[1];

    if (sub == 0x10) {
      Serial.println("[Sterzo] 0x10 challenge request -> respond");
      uint8_t resp[4] = {0x03, 0x10, 0x12, 0x34};
      pSterzoChallenge->setValue(resp, 4);
      pSterzoChallenge->indicate();
    }
    else if (sub == 0x11) {
      Serial.println("[Sterzo] 0x11 auth confirm -> SUCCESS");
      uint8_t resp[4] = {0x03, 0x11, 0xFF, 0xFF};
      pSterzoChallenge->setValue(resp, 4);
      pSterzoChallenge->indicate();
      sterzoAuthOK = true;
      sendSterzoAngle();
    }
    else if (sub == 0x12 && len >= 6) {
      uint32_t seed = ((uint32_t)b[2]) | ((uint32_t)b[3] << 8)
                    | ((uint32_t)b[4] << 16) | ((uint32_t)b[5] << 24);
      uint32_t pw = sterzoHashed(seed);
      Serial.printf("[Sterzo] 0x12 seed=0x%08X pw=0x%08X\n", seed, pw);
      uint8_t resp[6] = {0x03, 0x12,
                         (uint8_t)(pw), (uint8_t)(pw >> 8),
                         (uint8_t)(pw >> 16), (uint8_t)(pw >> 24)};
      pSterzoChallenge->setValue(resp, 6);
      pSterzoChallenge->indicate();
    }
    else if (sub == 0x13) {
      Serial.println("[Sterzo] 0x13 auth done -> SUCCESS");
      sterzoAuthOK = true;
      uint8_t resp[3] = {0x03, 0x13, 0xFF};
      pSterzoChallenge->setValue(resp, 3);
      pSterzoChallenge->indicate();
      sendSterzoAngle();
    }
    else {
      Serial.printf("[Sterzo] unexpected sub 0x%02X (ignored)\n", sub);
    }
  }
};

class Char30DescCallbacks : public BLEDescriptorCallbacks {
  void onWrite(BLEDescriptor* pDescriptor) override {
    uint8_t* val = pDescriptor->getValue();
    ntf30On = (val != nullptr && (val[0] & 0x01));
    Serial.printf("[Sterzo] char30 CCCD=%02X\n", val ? val[0] : 0);
    if (ntf30On) sendSterzoAngle();
  }
};
class Char32DescCallbacks : public BLEDescriptorCallbacks {
  void onWrite(BLEDescriptor* pDescriptor) override {
    uint8_t* val = pDescriptor->getValue();
    ind32On = (val != nullptr && (val[0] & 0x02));
    Serial.printf("[Sterzo] char32 CCCD=%02X\n", val ? val[0] : 0);
    if (ind32On) {
      lastChallengeMs = millis();
      uint8_t challenge[4] = {0x03, 0x10, 0x12, 0x34};
      pSterzoChallenge->setValue(challenge, 4);
      pSterzoChallenge->indicate();
    }
  }
};

// ============================================================
// BLE 连接回调
// ============================================================
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    Serial.println("[BLE] Client connected.");
    bleConnected    = true;
    sendNow         = true;
    sterzoAuthOK    = false;
    ind32On         = false;
    ntf30On         = false;
    lastChallengeMs = millis();
  }
  void onDisconnect(BLEServer*) override {
    Serial.println("[BLE] Client disconnected.");
    bleConnected = false;
    sterzoAuthOK = false;
    ind32On      = false;
    ntf30On      = false;
    lastCrankMs  = 0;
    BLEDevice::startAdvertising();
  }
};

// ============================================================
// 自动回正
// ============================================================
void updateAutoCenter() {
  if (!autoCenter || !bleConnected || steeringAngle == 0.0f) return;
  if (millis() - lastSteerCmdMs < (unsigned long)autoDelaySec * 1000UL) return;
  if (steeringAngle > 0) {
    steeringAngle = max(0.0f, steeringAngle - autoStep);
  } else {
    steeringAngle = min(0.0f, steeringAngle + autoStep);
  }
  sendSterzoAngle();
}

// ============================================================
// 场景预设
// ============================================================
struct Preset {
  int  pwr;
  int  rpm;
  int  fluct;
  int  autoMode;   // -1 表示不改变自动模式；0=关闭自动；1/2/3=开启对应自动程序
  int  autoLo;
  int  autoHi;
  int  autoPeriod;
};
static const Preset PRESETS[] = {
  /*0 平路巡航*/ {150, 85, 10, 0,  0,   0,   60},
  /*1 缓坡    */ {200, 80, 15, 0,  0,   0,   60},
  /*2 爬坡    */ {250, 75, 15, 0,  0,   0,   60},
  /*3 陡坡冲刺*/ {300, 70, 20, 0,  0,   0,   60},
  /*4 恢复    */ {100, 90,  5, 0,  0,   0,   60},
  /*5 渐进爬坡*/ {150, 75, 10, 2, 120, 300, 45},  // 阶梯爬升 5 档，每档45s
};
static const int PRESET_COUNT = sizeof(PRESETS) / sizeof(PRESETS[0]);

void applyPreset(int id) {
  if (id < 0 || id >= PRESET_COUNT) return;
  const Preset& p = PRESETS[id];
  baseP   = p.pwr;
  cad     = p.rpm;
  fluct   = p.fluct;
  if (p.autoMode >= 0) {
    autoPwrMode = p.autoMode;
    if (p.autoMode > 0) {
      autoPwrMin    = p.autoLo;
      autoPwrMax    = p.autoHi;
      autoPwrPeriod = p.autoPeriod;
      autoPwrStartMs = millis();
      autoRandSlot   = 0;
    }
  }
  // 预设应用后重置心率滞后缓冲到当前有效功率，避免滞后拖太久；
  // 但不再瞬时跳变 currentHR，让心率经指数平滑自然过渡到新目标（消除尖峰）
  int eff = effectiveBaseP();
  for (int i = 0; i < HR_BUF_SIZE; i++) hrBuf[i] = (int16_t)eff;
  saveParams();
  sendNow = true;
  Serial.printf("[Preset] id=%d pwr=%d rpm=%d autoMode=%d\n", id, baseP, cad, autoPwrMode);
}

// ============================================================
// Web 页面
// ============================================================
const char html[] PROGMEM = R"raw(
<html>
<head>
<meta charset=UTF-8>
<meta name=viewport content="width=device-width">
<title>ESP32 Zwift 控制台</title>
<style>
  body{font-family:Arial;margin:16px;background:#f4f6f8;color:#333}
  .card{max-width:480px;margin:auto;padding:18px 20px;border:1px solid #d8dee4;border-radius:12px;background:#fff;box-shadow:0 2px 8px rgba(0,0,0,.05)}
  h2{margin:0 0 12px;font-size:1.25em}
  h3{margin:16px 0 6px;font-size:1em;color:#1a73e8;border-bottom:1px solid #eceff1;padding-bottom:4px}
  .baseP{background:#fff3e0;padding:10px;border-radius:8px;margin-bottom:10px;font-size:1.05em;text-align:center}
  .baseP b{color:#e65100;font-size:1.35em}
  .autoTag{display:inline-block;background:#1a73e8;color:#fff;border-radius:5px;padding:2px 7px;font-size:.72em;vertical-align:middle;margin-left:6px}
  .autoTag.off{background:#bdbdbd}
  .status{background:#f5f7fa;padding:10px 12px;border-radius:8px;margin-bottom:12px;font-size:.95em;line-height:1.7}
  .status b{color:#1a73e8}
  .dot{display:inline-block;width:9px;height:9px;border-radius:50%;margin-right:5px;background:#ccc}
  .dot.on{background:#4CAF50;box-shadow:0 0 6px #4CAF50}
  .auth{font-size:.85em;color:#999;margin-top:2px}
  .auth.ok{color:#4CAF50;font-weight:bold}
  .steer-row{display:flex;gap:6px;margin:10px 0}
  .steer-btn{flex:1;padding:12px 0;font-size:1.05em;border:none;border-radius:8px;cursor:pointer;color:#fff;background:#2196F3}
  .steer-btn:active{background:#1565C0}
  .steer-btn.gray{background:#757575}
  input[type=number],select{width:100%;padding:7px;margin:4px 0 8px;box-sizing:border-box;border:1px solid #ccd;border-radius:6px;background:#fff}
  input[type=range]{width:100%;margin:6px 0}
  input[type=submit]{background:#4CAF50;color:#fff;border:none;cursor:pointer;padding:10px;width:100%;border-radius:6px;font-size:1em;margin-top:6px}
  input[type=submit]:hover{background:#43a047}
  .lbl{font-weight:bold;margin-top:8px;text-align:left;font-size:.92em}
  .cur{color:#777;font-weight:normal}
  .hr-check{display:flex;align-items:center;justify-content:space-between;gap:8px;margin:8px 0;font-size:.92em}
  .row2{display:flex;gap:8px}
  .row2>div{flex:1}
  .btn2{display:flex;gap:8px;margin-top:10px}
  .btn2 button{flex:1;padding:9px;border:none;border-radius:6px;cursor:pointer;color:#fff;font-size:.9em}
  .btn-reset{background:#ff9800}
  .btn-reboot{background:#607d8b}
  .preset{display:flex;flex-wrap:wrap;gap:6px;margin:6px 0}
  .preset button{flex:1 1 30%;padding:9px 4px;border:1px solid #90caf9;border-radius:7px;background:#e3f2fd;color:#1565c0;cursor:pointer;font-size:.85em}
  .preset button.climb{background:#fff3e0;border-color:#ffcc80;color:#e65100}
  .keybox{background:#f3f8ff;border:1px solid #bbdefb;border-radius:8px;padding:9px 11px;font-size:.9em;margin:6px 0}
  .keybox b{color:#1a73e8}
  .modeswitch{background:#1a73e8;color:#fff;border:none;border-radius:6px;padding:5px 11px;cursor:pointer;font-size:.85em}
  .modeswitch:active{background:#0d47a1}
  .hint{font-size:.78em;color:#888;margin:2px 0 8px;text-align:left}
  .foot{font-size:.8em;color:#999;margin-top:12px;text-align:center;line-height:1.6}
</style>
</head>
<body>
<div class=card>
  <h2>ESP32 Zwift 控制台</h2>
  <div class=baseP>基础功率：<b id=baseP>-</b> W <span class="autoTag off" id=autoTag>手动</span></div>
  <div class=status>
    <span class=dot id=dot></span> 连接 <b id=conn>-</b>
    &nbsp;|&nbsp; 实际 <b id=pwr>-</b> W &nbsp;|&nbsp; 踏频 <b id=cad>-</b> rpm
    <br>心率 <b id=hr>-</b> bpm &nbsp;|&nbsp; 角度 <b id=ang>-</b>°
    <br>BOOT 键模式 <b id=bmode>功率</b>
    <div class=auth id=auth>握手未完成</div>
  </div>

  <h3>场景预设（一键）</h3>
  <div class=preset>
    <button onclick="preset(0)">平路巡航<br><small>150W/85</small></button>
    <button onclick="preset(1)">缓坡<br><small>200W/80</small></button>
    <button onclick="preset(2)">爬坡<br><small>250W/75</small></button>
    <button onclick="preset(3)">陡坡冲刺<br><small>300W/70</small></button>
    <button onclick="preset(4)">恢复<br><small>100W/90</small></button>
    <button class=climb onclick="preset(5)">渐进爬坡<br><small>120→300W 自动</small></button>
  </div>

  <h3>转向控制</h3>
  <div class=steer-row>
    <button class=steer-btn onclick="steer('left')">◀ 左转</button>
    <button class=steer-btn onclick="steer('right')">右转 ▶</button>
  </div>
  <div class=steer-row>
    <button class=steer-btn gray onclick="steer('center')">回正</button>
  </div>
  <div class=lbl>角度滑杆：<span class=cur id=sliderVal>0°</span></div>
  <input type=range id=angleSlider min=-%SLIM% max=%SLIM% step=1 value=0 oninput="setAngle(this.value)">

  <h3>BOOT 键控制</h3>
  <div class=keybox>
    当前模式：<b id=bmode2>功率</b> &nbsp;
    <button class=modeswitch onclick="toggleMode()">切换为 <span id=bmodeNext>转向</span></button>
    <div class=hint id=keyHelp></div>
  </div>

  <form action=/update method=POST>
    <h3>定时自动变功率</h3>
    <div class=lbl>程序模式</div>
    <select name=apMode>
      <option value=0 %APSEL0%>关闭（手动功率）</option>
      <option value=1 %APSEL1%>正弦周期（平滑起伏）</option>
      <option value=2 %APSEL2%>阶梯爬升循环</option>
      <option value=3 %APSEL3%>随机漫游</option>
    </select>
    <div class=hint>启用后自动接管功率，心率随之变化；手动功率框仍作为上限参考/关闭后恢复值。</div>
    <div class=row2>
      <div><div class=lbl>最小功率 (W)</div><input type=number name=apMin min=0 max=1000 value=%APMIN%></div>
      <div><div class=lbl>最大功率 (W)</div><input type=number name=apMax min=0 max=1000 value=%APMAX%></div>
    </div>
    <div class=row2>
      <div><div class=lbl>周期/每档 (秒)</div><input type=number name=apPeriod min=2 max=3600 value=%APPERIOD%></div>
      <div><div class=lbl>阶梯档数 (2-8)</div><input type=number name=apSteps min=2 max=8 value=%APSTEPS%></div>
    </div>

    <h3>手动功率 / 踏频</h3>
    <div class=lbl>基础功率 (W) <span class=cur>(当前设定 %B%)</span></div>
    <input type=number name=baseP min=0 max=1000 value=%B%>
    <div class=row2>
      <div><div class=lbl>踏频 (RPM)</div><input type=number name=cad min=0 max=200 value=%C%></div>
      <div><div class=lbl>踏频抖动 (±rpm)</div><input type=number name=cadJ min=0 max=30 value=%CJ%></div>
    </div>
    <div class=lbl>功率波动 (±W)</div>
    <input type=number name=fluct min=0 max=50 value=%F%>

    <h3>心率模型（储备心率）</h3>
    <div class=hr-check>
      <label>心率广播</label>
      <span><input type=checkbox name=hrEnable %HRCHECK%> %HRTEXT%</span>
    </div>
    <div class=row2>
      <div><div class=lbl>最小心率 (bpm)</div><input type=number name=hrMin min=40 max=150 value=%HRMIN%></div>
      <div><div class=lbl>最大心率 (bpm)</div><input type=number name=hrMax min=100 max=220 value=%HRMAX%></div>
    </div>
    <div class=row2>
      <div><div class=lbl>起点功率 (W)</div><input type=number name=hrPLo min=0 max=500 value=%HRPLO%></div>
      <div><div class=lbl>满量程功率 (W)</div><input type=number name=hrPHi min=50 max=1000 value=%HRPHI%></div>
    </div>
    <div class=row2>
      <div><div class=lbl>上升速率 (bpm/s)</div><input type=number name=hrUp min=0.5 max=10 step=0.5 value=%HRUP%></div>
      <div><div class=lbl>下降速率 (bpm/s)</div><input type=number name=hrDn min=0.5 max=10 step=0.5 value=%HRDN%></div>
    </div>
    <div class=row2>
      <div><div class=lbl>滞后 (秒)</div><input type=number name=hrLag min=0 max=55 value=%HRLAG%></div>
      <div><div class=lbl>抖动 (±bpm)</div><input type=number name=hrJit min=0 max=5 value=%HRJIT%></div>
    </div>

    <h3>转向参数</h3>
    <div class=row2>
      <div><div class=lbl>每次步进 (°)</div><input type=number name=stStep min=1 max=30 step=1 value=%STSTEP%></div>
      <div><div class=lbl>最大角度 (°)</div><input type=number name=stLim min=5 max=45 step=1 value=%STLIM%></div>
    </div>
    <div class=hr-check>
      <label>松开自动回正</label>
      <span><input type=checkbox name=autoC %AUTOCHECK%> %AUTOTEXT%</span>
    </div>
    <div class=row2>
      <div><div class=lbl>回正延时 (秒)</div><input type=number name=acDelay min=0 max=30 value=%ACDELAY%></div>
      <div><div class=lbl>回正速度 (°/步)</div><input type=number name=acStep min=1 max=20 step=1 value=%ACSTEP%></div>
    </div>
    <div class=hr-check>
      <label>BOOT 键转向反转</label>
      <span><input type=checkbox name=btnRev %BREVCHECK%> %BREVTEXT%</span>
    </div>
    <div class=hint>勾选后：转向模式下短按右转、长按左转；不勾选则相反。仅影响 BOOT 键，不影响上方网页左右转按钮。</div>

    <input type=submit value="应用设置">
  </form>
  <div class=btn2>
    <button class=btn-reset onclick="act('reset')">恢复默认</button>
    <button class=btn-reboot onclick="act('reboot')">重启设备</button>
  </div>
  <div class=foot>
    设置自动保存 · 转向握手/广播重启生效<br>
    BOOT 键双击切换 功率/转向 模式 · 长按减功率不受限<br>
    D4 灯：连接状态 · D5 灯：灭=功率模式 / 亮=转向模式
  </div>
</div>
<script>
function steer(dir){ fetch('/steer?dir='+dir).catch(()=>{}); }
function setAngle(v){
  document.getElementById('sliderVal').textContent = v+'°';
  fetch('/setangle?v='+v).catch(()=>{});
}
function preset(id){ fetch('/preset?id='+id).then(()=>refresh()).catch(()=>{}); }
function act(a){
  if(a=='reset' && !confirm('确定恢复全部默认设置并重启？')) return;
  fetch('/act?do='+a).catch(()=>{});
  if(a=='reboot') setTimeout(()=>location.reload(), 3000);
}
function toggleMode(){ fetch('/act?do=bootmode').then(()=>refresh()).catch(()=>{}); }
var APNAMES=['手动','正弦周期','阶梯爬升','随机漫游'];
var BNAMES=['功率','转向'];
function keyHelp(bmode, rev){
  if(bmode==0) return '短按 +20W / 长按每秒 -10W 可一直按住；双击切到转向模式（手动调功率会自动退出定时程序）';
  return '短按 '+(rev?'右':'左')+'转一档 / 长按 '+(rev?'左':'右')+'转连续；双击切回功率模式；回正请用上方「回正」按钮或开启自动回正';
}
function refresh(){
  fetch('/status').then(r=>r.json()).then(d=>{
    document.getElementById('baseP').textContent = d.eff;
    document.getElementById('pwr').textContent    = d.power;
    document.getElementById('cad').textContent    = d.cad;
    document.getElementById('hr').textContent     = d.hr;
    document.getElementById('ang').textContent    = d.angle.toFixed(0);
    document.getElementById('conn').textContent   = d.connected ? '已连接' : '未连接';
    const tag=document.getElementById('autoTag');
    tag.textContent=APNAMES[d.apmode]||'手动';
    if(d.apmode>0) tag.classList.remove('off'); else tag.classList.add('off');
    const dot=document.getElementById('dot');
    if(d.connected) dot.classList.add('on'); else dot.classList.remove('on');
    const authEl = document.getElementById('auth');
    if(d.auth){ authEl.textContent='✓ 转向握手成功'; authEl.classList.add('ok'); }
    else if(d.connected){ authEl.textContent='已连接（直连角度）'; authEl.classList.remove('ok'); }
    else { authEl.textContent='握手未完成'; authEl.classList.remove('ok'); }
    const s=document.getElementById('angleSlider');
    if(document.activeElement!==s){
      s.value=Math.round(d.angle);
      document.getElementById('sliderVal').textContent=Math.round(d.angle)+'°';
    }
    const bn=BNAMES[d.bmode]||'功率';
    document.getElementById('bmode').textContent   = bn;
    document.getElementById('bmode2').textContent  = bn;
    document.getElementById('bmodeNext').textContent = BNAMES[d.bmode?0:1];
    document.getElementById('keyHelp').textContent = keyHelp(d.bmode, d.brev);
  }).catch(()=>{});
}
refresh(); setInterval(refresh, 500);
</script>
</body>
</html>
)raw";

void handleRoot() {
  String page = html;
  page.replace("%B%",        String(baseP));
  page.replace("%C%",        String(cad));
  page.replace("%CJ%",       String(cadJitter));
  page.replace("%F%",        String(fluct));
  page.replace("%HRCHECK%",  heartRateEnabled ? "checked" : "");
  page.replace("%HRTEXT%",   heartRateEnabled ? "开启" : "关闭");
  page.replace("%HRMIN%",    String(hrMin));
  page.replace("%HRMAX%",    String(hrMax));
  page.replace("%HRPLO%",    String(hrPowerLow));
  page.replace("%HRPHI%",    String(hrPowerHigh));
  page.replace("%HRUP%",     String(hrRisePerSec, 1));
  page.replace("%HRDN%",     String(hrFallPerSec, 1));
  page.replace("%HRLAG%",    String(hrLagSec));
  page.replace("%HRJIT%",    String(hrJitter));
  page.replace("%STSTEP%",   String(steerStep, 0));
  page.replace("%SLIM%",     String((int)steerLimit));
  page.replace("%STLIM%",    String(steerLimit, 0));
  page.replace("%AUTOCHECK%", autoCenter ? "checked" : "");
  page.replace("%AUTOTEXT%",  autoCenter ? "开启" : "关闭");
  page.replace("%ACDELAY%",  String(autoDelaySec));
  page.replace("%ACSTEP%",   String(autoStep, 0));
  page.replace("%BREVCHECK%", btnSteerRev ? "checked" : "");
  page.replace("%BREVTEXT%",  btnSteerRev ? "已反转（右转/左转）" : "未反转（左转/右转）");
  // 自动功率
  for (int i = 0; i < 4; i++) {
    String key = "%APSEL" + String(i) + "%";
    page.replace(key, autoPwrMode == i ? "selected" : "");
  }
  page.replace("%APMIN%",    String(autoPwrMin));
  page.replace("%APMAX%",    String(autoPwrMax));
  page.replace("%APPERIOD%", String(autoPwrPeriod));
  page.replace("%APSTEPS%",  String(autoPwrSteps));
  server.send(200, "text/html", page);
}

void handleUpdate() {
  if (!server.hasArg("baseP") || !server.hasArg("cad")) {
    server.send(400, "", "missing args");
    return;
  }
  baseP      = constrain(server.arg("baseP").toInt(), 0, 1000);
  cad        = constrain(server.arg("cad").toInt(),   0, 200);
  fluct      = server.hasArg("fluct") ? constrain(server.arg("fluct").toInt(), 0, 50) : fluct;
  cadJitter  = server.hasArg("cadJ")  ? constrain(server.arg("cadJ").toInt(), 0, 30) : cadJitter;
  heartRateEnabled = server.hasArg("hrEnable");

  hrMin        = server.hasArg("hrMin") ? constrain(server.arg("hrMin").toInt(), 40, 150) : hrMin;
  hrMax        = server.hasArg("hrMax") ? constrain(server.arg("hrMax").toInt(), 100, 220) : hrMax;
  hrPowerLow   = server.hasArg("hrPLo") ? constrain(server.arg("hrPLo").toInt(), 0, 500) : hrPowerLow;
  hrPowerHigh  = server.hasArg("hrPHi") ? constrain(server.arg("hrPHi").toInt(), 50, 1000) : hrPowerHigh;
  hrRisePerSec = server.hasArg("hrUp")  ? constrain(server.arg("hrUp").toFloat(), 0.5f, 10.0f) : hrRisePerSec;
  hrFallPerSec = server.hasArg("hrDn")  ? constrain(server.arg("hrDn").toFloat(), 0.5f, 10.0f) : hrFallPerSec;
  hrLagSec     = server.hasArg("hrLag") ? constrain(server.arg("hrLag").toInt(), 0, HR_BUF_SIZE - 1) : hrLagSec;
  hrJitter     = server.hasArg("hrJit") ? constrain(server.arg("hrJit").toInt(), 0, 5) : hrJitter;
  if (hrMax <= hrMin + 5) hrMax = hrMin + 5;
  if (hrPowerHigh <= hrPowerLow) hrPowerHigh = hrPowerLow + 10;

  steerStep   = server.hasArg("stStep") ? constrain(server.arg("stStep").toFloat(), 1.0f, 30.0f) : steerStep;
  steerLimit  = server.hasArg("stLim")  ? constrain(server.arg("stLim").toFloat(), 5.0f, 45.0f) : steerLimit;
  autoCenter  = server.hasArg("autoC");
  autoDelaySec= server.hasArg("acDelay")? constrain(server.arg("acDelay").toInt(), 0, 30) : autoDelaySec;
  autoStep    = server.hasArg("acStep") ? constrain(server.arg("acStep").toFloat(), 1.0f, 20.0f) : autoStep;
  btnSteerRev = server.hasArg("btnRev");
  steeringAngle = constrain(steeringAngle, -steerLimit, steerLimit);

  // 自动功率参数（改动则重置计时）
  bool apChanged = false;
  int newMode = server.hasArg("apMode") ? constrain(server.arg("apMode").toInt(), 0, 3) : autoPwrMode;
  int newMin  = server.hasArg("apMin")  ? constrain(server.arg("apMin").toInt(), 0, 1000) : autoPwrMin;
  int newMax  = server.hasArg("apMax")  ? constrain(server.arg("apMax").toInt(), 0, 1000) : autoPwrMax;
  int newPer  = server.hasArg("apPeriod")? constrain(server.arg("apPeriod").toInt(), 2, 3600) : autoPwrPeriod;
  int newSt   = server.hasArg("apSteps") ? constrain(server.arg("apSteps").toInt(), 2, 8) : autoPwrSteps;
  if (newMax <= newMin) newMax = newMin + 10;
  if (newMode != autoPwrMode || newMin != autoPwrMin || newMax != autoPwrMax ||
      newPer != autoPwrPeriod || newSt != autoPwrSteps) apChanged = true;
  autoPwrMode   = newMode;
  autoPwrMin    = newMin;
  autoPwrMax    = newMax;
  autoPwrPeriod = newPer;
  autoPwrSteps  = newSt;
  if (apChanged) {
    autoPwrStartMs = millis();
    autoRandSlot   = 0;
    // 重置心率缓冲到当前有效功率，避免模式切换时滞后拖太久
    int eff = effectiveBaseP();
    for (int i = 0; i < HR_BUF_SIZE; i++) hrBuf[i] = (int16_t)eff;
  }

  saveParams();
  sendNow = true;
  server.sendHeader("Location", "/", true);
  server.send(302, "", "");
}

void handleStatus() {
  int pwr = bleConnected ? lastSentPower : effectiveBaseP();
  int hr  = displayHR();
  String json = "{\"base\":"    + String(baseP)
              + ",\"eff\":"     + String(effectiveBaseP())
              + ",\"apmode\":"  + String(autoPwrMode)
              + ",\"power\":"   + String(pwr)
              + ",\"cad\":"     + String(computeCadence())
              + ",\"hr\":"      + String(hr)
              + ",\"angle\":"   + String(steeringAngle, 1)
              + ",\"connected\":" + (bleConnected ? "true" : "false")
              + ",\"auth\":"      + (sterzoAuthOK ? "true" : "false")
              + ",\"bmode\":"     + String(bootMode)
              + ",\"brev\":"      + (btnSteerRev ? "true" : "false")
              + "}";
  server.send(200, "application/json", json);
}

void handleSteer() {
  if (server.hasArg("dir")) {
    String dir = server.arg("dir");
    if      (dir == "left")   steeringAngle = constrain(steeringAngle - steerStep, -steerLimit, steerLimit);
    else if (dir == "right")  steeringAngle = constrain(steeringAngle + steerStep, -steerLimit, steerLimit);
    else if (dir == "center") steeringAngle = 0.0f;
    lastSteerCmdMs = millis();
    Serial.printf("[Steer] angle = %.1f\n", steeringAngle);
    sendSterzoAngle();
  }
  server.send(200, "text/plain", "OK");
}

void handleSetAngle() {
  if (server.hasArg("v")) {
    steeringAngle = constrain(server.arg("v").toFloat(), -steerLimit, steerLimit);
    lastSteerCmdMs = millis();
    sendSterzoAngle();
  }
  server.send(200, "text/plain", "OK");
}

void handlePreset() {
  if (server.hasArg("id")) {
    applyPreset(server.arg("id").toInt());
  }
  server.send(200, "text/plain", "OK");
}

void handleAct() {
  if (server.hasArg("do")) {
    String a = server.arg("do");
    if (a == "reset") { server.send(200, "text/plain", "OK"); resetParams(); return; }
    else if (a == "reboot") { server.send(200, "text/plain", "OK"); delay(200); ESP.restart(); return; }
    else if (a == "bootmode") {
      bootMode = 1 - bootMode;
      modeLedUntilMs = millis() + 1500;   // LED 快闪提示
      saveParams();
      Serial.printf("[BTN] MODE -> %s\n", bootMode ? "STEER" : "POWER");
    }
  }
  server.send(200, "text/plain", "OK");
}

// ============================================================
// setup
// ============================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  randomSeed(esp_random());
  loadParams();
  autoPwrStartMs = millis();
  autoRandSlot   = 0;
  autoRandTarget = autoPwrMin;

  for (int i = 0; i < HR_BUF_SIZE; i++) hrBuf[i] = (int16_t)effectiveBaseP();
  currentHR      = mapPowerToHR(effectiveBaseP());
  hrTargetSmooth = currentHR;

  pinMode(LED_PIN, OUTPUT);
  pinMode(LED2_PIN, OUTPUT);
  setLedState(true);
  setLed2State(false);
  pinMode(BTN_PIN, INPUT_PULLUP);

  // ---------- WiFi AP + Web ----------
  WiFi.mode(WIFI_AP);
  WiFi.softAP("PowerMeter", NULL);
  server.on("/",        handleRoot);
  server.on("/update",  HTTP_POST, handleUpdate);
  server.on("/status",  handleStatus);
  server.on("/steer",   handleSteer);
  server.on("/setangle",handleSetAngle);
  server.on("/preset",  handlePreset);
  server.on("/act",     handleAct);
  server.begin();
  Serial.println("WiFi AP 192.168.4.1");

  // ---------- BLE ----------
  BLEDevice::init("Zwift Sterzo");
  BLEServer *pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());

  // ---- Cycling Power ----
  BLEService *pPowerService = pServer->createService(POWER_SERVICE_UUID);
  pPowerChar = pPowerService->createCharacteristic(
    POWER_MEASUREMENT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pPowerChar->addDescriptor(new BLE2902());

  BLECharacteristic *pFeat = pPowerService->createCharacteristic(
    POWER_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
  uint8_t featData[4] = {0x00, 0x00, 0x00, 0x00};
  pFeat->setValue(featData, 4);

  BLECharacteristic *pLoc = pPowerService->createCharacteristic(
    POWER_LOCATION_UUID, BLECharacteristic::PROPERTY_READ);
  uint8_t loc = 12;
  pLoc->setValue(&loc, 1);
  pPowerService->start();

  // ---- Heart Rate ----
  BLEService *pHRService = pServer->createService(HEART_RATE_SERVICE_UUID);
  pHRChar = pHRService->createCharacteristic(
    HEART_RATE_MEASURE_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pHRChar->addDescriptor(new BLE2902());
  pHRService->start();

  // ---- Cycling Speed and Cadence ----
  BLEService *pCSCService = pServer->createService(CSC_SERVICE_UUID);
  pCSCChar = pCSCService->createCharacteristic(
    CSC_MEASUREMENT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pCSCChar->addDescriptor(new BLE2902());

  BLECharacteristic *pCSCFeat = pCSCService->createCharacteristic(
    CSC_FEATURE_UUID, BLECharacteristic::PROPERTY_READ);
  uint8_t cscFeat[2] = {0x02, 0x00};
  pCSCFeat->setValue(cscFeat, 2);
  pCSCService->start();

  // ---- Sterzo Steering ----
  BLEService *pSterzoService = pServer->createService(STERZO_SERVICE_UUID);

  pSterzoChar14 = pSterzoService->createCharacteristic(
    STERZO_CHAR14_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  pSterzoChar14->addDescriptor(new BLE2902());
  uint8_t ff = 0xFF;
  pSterzoChar14->setValue(&ff, 1);

  pSterzoMeasurement = pSterzoService->createCharacteristic(
    STERZO_MEASUREMENT_UUID, BLECharacteristic::PROPERTY_NOTIFY);
  p2902Char30 = new BLE2902();
  p2902Char30->setCallbacks(new Char30DescCallbacks());
  pSterzoMeasurement->addDescriptor(p2902Char30);
  uint8_t zeroAngle[4] = {0, 0, 0, 0};
  pSterzoMeasurement->setValue(zeroAngle, 4);

  pSterzoControl = pSterzoService->createCharacteristic(
    STERZO_CONTROL_UUID,
    (BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR));
  pSterzoControl->setCallbacks(new SterzoControlCallbacks());

  pSterzoChallenge = pSterzoService->createCharacteristic(
    STERZO_CHALLENGE_UUID, BLECharacteristic::PROPERTY_INDICATE);
  p2902Char32 = new BLE2902();
  p2902Char32->setCallbacks(new Char32DescCallbacks());
  pSterzoChallenge->addDescriptor(p2902Char32);
  uint8_t initChallenge[4] = {0x03, 0x10, 0x12, 0x34};
  pSterzoChallenge->setValue(initChallenge, 4);

  pSterzoService->start();

  // ---------- 广播 ----------
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID(STERZO_SERVICE_UUID);
  pAdvertising->addServiceUUID(POWER_SERVICE_UUID);
  pAdvertising->addServiceUUID(HEART_RATE_SERVICE_UUID);
  pAdvertising->setScanResponse(true);
  pAdvertising->setMinPreferred(0x06);

  BLEAdvertisementData scanRespData;
  scanRespData.setName("Zwift Sterzo");
  pAdvertising->setScanResponseData(scanRespData);

  BLEDevice::startAdvertising();

  Serial.println("BLE ready: CPS + HR + CSC + Sterzo (v8)");
}

// ============================================================
// loop
// ============================================================
void loop() {
  server.handleClient();

  // ---------- 按键（去抖动）：双击切换 功率/转向 模式，长按不参与双击 ----------
  static int           lastRawBtn      = HIGH;
  static int           stableBtn       = HIGH;
  static unsigned long lastBtnChangeMs = 0;
  static bool          btnPressed      = false;
  static unsigned long pressStartMs    = 0;
  static unsigned long lastRepeatMs    = 0;
  static bool          pendingClick    = false;   // 有一次短按待确认（可能是双击第一下）
  static unsigned long pendingClickMs  = 0;

  int rawBtn = digitalRead(BTN_PIN);
  if (rawBtn != lastRawBtn) {
    lastRawBtn      = rawBtn;
    lastBtnChangeMs = millis();
  }

  long shortLimit  = (bootMode == 0) ? LONG_PRESS_MS      : STEER_SHORT_MS;
  long repeatStart = shortLimit;
  long repeatInt   = (bootMode == 0) ? REPEAT_INTERVAL_MS : STEER_REPEAT_MS;

  if (millis() - lastBtnChangeMs >= DEBOUNCE_MS && stableBtn != rawBtn) {
    stableBtn = rawBtn;
    if (stableBtn == LOW && !btnPressed) {
      btnPressed   = true;
      pressStartMs = millis();
      lastRepeatMs = pressStartMs;
      Serial.println("[BTN] DOWN");
    }
    else if (stableBtn == HIGH && btnPressed) {
      btnPressed = false;
      unsigned long hold = millis() - pressStartMs;
      Serial.printf("[BTN] UP (hold=%lu ms, mode=%s)\n", hold, bootMode ? "STEER" : "POWER");
      if (hold < shortLimit) {
        // 短按释放：判定是否为双击的第二下
        if (pendingClick && (millis() - pendingClickMs <= DOUBLE_CLICK_MS)) {
          pendingClick   = false;
          bootMode       = 1 - bootMode;
          modeLedUntilMs = millis() + 1500;
          saveParams();
          Serial.printf("[BTN] DOUBLE -> MODE %s\n", bootMode ? "STEER" : "POWER");
        } else {
          pendingClick   = true;
          pendingClickMs = millis();
        }
      } else {
        // 长按释放：不参与双击判定
        pendingClick = false;
      }
    }
  }

  if (btnPressed) {
    unsigned long hold = millis() - pressStartMs;
    if (hold >= repeatStart && millis() - lastRepeatMs >= repeatInt) {
      // 长按连发（可无限按住，绝不切模式）
      lastRepeatMs = millis();
      pendingClick = false;
      if (bootMode == 0) {
        if (autoPwrMode != 0) autoPwrMode = 0;
        baseP = max(baseP - STEP_WATT, 0);
        sendNow = true;
        saveParams();
        Serial.printf("[BTN] long - : baseP=%d W\n", baseP);
      } else {
        float dir = btnSteerRev ? -1.0f : 1.0f;   // 默认反转：长按左转
        steeringAngle = constrain(steeringAngle + dir * steerStep, -steerLimit, steerLimit);
        lastSteerCmdMs = millis();
        sendSterzoAngle();
        Serial.printf("[BTN] long steer %s : angle=%.1f\n", dir < 0 ? "left" : "right", steeringAngle);
      }
    }
  }

  // 单击确认：超过双击窗口且无第二下 -> 执行短按动作
  if (pendingClick && !btnPressed && millis() - pendingClickMs >= DOUBLE_CLICK_MS) {
    pendingClick = false;
    if (bootMode == 0) {
      if (autoPwrMode != 0) autoPwrMode = 0;   // 手动干预 -> 退出自动程序
      baseP = min(baseP + STEP_WATT_UP, 1000);
      sendNow = true;
      saveParams();
      Serial.printf("[BTN] short + : baseP=%d W\n", baseP);
    } else {
      float dir = btnSteerRev ? 1.0f : -1.0f;   // 默认反转：短按右转
      steeringAngle = constrain(steeringAngle + dir * steerStep, -steerLimit, steerLimit);
      lastSteerCmdMs = millis();
      sendSterzoAngle();
      Serial.printf("[BTN] short steer %s : angle=%.1f\n", dir > 0 ? "right" : "left", steeringAngle);
    }
  }

  // ---------- 1Hz 主任务 ----------
  static unsigned long lastTickMs = 0;
  if (millis() - lastTickMs >= 1000) {
    lastTickMs = millis();
    updateHeartRate();
    sendPowerNotify();
    sendHRNotify();
    sendSterzoAngle();
  }

  // 主动挑战重试
  if (bleConnected && ind32On && !sterzoAuthOK && millis() - lastChallengeMs >= 5000) {
    lastChallengeMs = millis();
    uint8_t challenge[4] = {0x03, 0x10, 0x12, 0x34};
    pSterzoChallenge->setValue(challenge, 4);
    pSterzoChallenge->indicate();
    Serial.println("[Sterzo] proactive challenge 0x10");
  }

  // 事件触发立即发送
  if (sendNow) {
    sendNow = false;
    sendPowerNotify();
    sendHRNotify();
  }

  // 每 100ms：踏频 + 自动回正
  static unsigned long last100ms = 0;
  if (millis() - last100ms >= 100) {
    last100ms = millis();
    updateAutoCenter();
  }
  checkCrank();

  // LED1 (D4/GPIO12)：BLE 连接状态指示（未连接常亮 / 已连接慢闪 / 模式切换快闪）
  static unsigned long lastLedToggle = 0;
  static bool          ledOn         = true;
  if (millis() < modeLedUntilMs) {
    if (millis() - lastLedToggle >= 150) {
      lastLedToggle = millis();
      ledOn = !ledOn;
      setLedState(ledOn);
    }
  } else if (bleConnected) {
    if (millis() - lastLedToggle >= 500) {
      lastLedToggle = millis();
      ledOn = !ledOn;
      setLedState(ledOn);
    }
  } else {
    setLedState(true);
    ledOn = true;
  }

  // LED2 (D5/GPIO13)：BOOT 键模式指示
  //   功率模式 = 灭；转向模式 = 常亮；切换瞬间 1.5s 与 D4 同步快闪
  if (millis() < modeLedUntilMs) {
    setLed2State(ledOn);
  } else {
    setLed2State(bootMode == 1);
  }

  delay(5);
}
