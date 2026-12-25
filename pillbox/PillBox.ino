/*
  八格智能定时小药盒 | LOLIN S2 Mini | Arduino-ESP32
  仅作课堂演示，使用白底模拟药包。四线 42 电机 + DRV8825，电机侧 12 V。
  引脚参照 https://dihuolab.github.io/weblog/workshops/drv8825-stepmotor.html
  串口 115200，换行结束。上电先对位：J 16 点动，H 8 把当前格登记为 8。
  N 在暂停时前进一格。T 07:59:50 校时并启动。S 查状态。STOP 暂停并消警。
  转动前手离开窗口。没有硬件防夹、回零或防丢步检测。
*/
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

// -------- 只需按实物和演示计划修改这里 --------
const uint8_t DIR_PIN = 2, STEP_PIN = 3, SLEEP_PIN = 4, RESET_PIN = 5;
const uint8_t M2_PIN = 6, M1_PIN = 7, M0_PIN = 8, EN_PIN = 9;
const uint8_t EYE = 1, BEEP = 11, LAMP = 15;
const int LED_ON = HIGH, BUZZ_ON = HIGH;     // 带驱动的高电平有源蜂鸣器模块
const int SLOTS = 8, REV = 200 * 16, DIR_SIGN = 1; // 改变前进方向用 -1
const int PER_SLOT = REV / SLOTS;            // 400 个 STEP 上升沿，直驱 45°
static_assert(REV % SLOTS == 0, "Need an integer pulse count per slot");
const int FULL_MAX = 1300, EMPTY_MIN = 2700; // 12 位 ADC 示例阈值，须用 S 实测
const uint32_t STABLE_MS = 800;
const int DAILY[] = {8 * 60, 12 * 60, 18 * 60}; // 例：14:30 写成 14 * 60 + 30
// --------------------------------------------

const int UNKNOWN = -1, VACANT = 0, LOADED = 1;
enum Motion { REST, WARNING, TURNING, SETTLING };
Motion motion = REST;
int slot = 0;                           // 0 表示还未人工确认格号
int stable = UNKNOWN, candidate = UNKNOWN;
uint32_t since = 0, sampled = 0, motionMs = 0, lastStep = 0;
int total = 0, remaining = 0;
bool running = false, pending = false, conflict = false;
uint32_t clockMs = 0, secondsToday = 0;

void signals(bool light, bool sound) {
  digitalWrite(LAMP, light ? LED_ON : !LED_ON);
  digitalWrite(BEEP, sound ? BUZZ_ON : !BUZZ_ON);
}

void driverOff() {
  digitalWrite(EN_PIN, HIGH);           // 关闭输出，停放时减少发热，不能防止手拨
  digitalWrite(STEP_PIN, LOW);
}

void forgetSample() {
  stable = candidate = UNKNOWN;
  sampled = millis();
}

// 点动之后格号未知。DIR 和 EN 比首个脉冲提前数毫秒就绪。
void beginTurn(int steps) {
  forgetSample();
  digitalWrite(DIR_PIN, steps > 0 ? HIGH : LOW);
  digitalWrite(EN_PIN, LOW);
  total = remaining = abs(steps);
  lastStep = micros();
  motion = TURNING;
  Serial.println("MOVING - hands clear");
}

void nextSlot() {
  beginTurn(DIR_SIGN * PER_SLOT);
}

void serviceMotor() {
  if (motion == WARNING && millis() - motionMs >= 2000) nextSlot();
  if (motion == TURNING) {
    // 课件 9.4 的缓启缓停思路。首尾各 50 脉冲放慢，每次循环最多发一个脉冲。
    int edge = total - remaining;
    if (remaining - 1 < edge) edge = remaining - 1;
    uint32_t gapUs = edge < 50 ? 5000 - 50 * edge : 2500;
    if (micros() - lastStep < gapUs) return;
    digitalWrite(STEP_PIN, HIGH);
    delayMicroseconds(5);               // DRV8825 高、低电平各至少 1.9 微秒
    digitalWrite(STEP_PIN, LOW);
    lastStep = micros();
    if (--remaining == 0) {
      motion = SETTLING;
      motionMs = millis();
    }
  }
  if (motion == SETTLING && millis() - motionMs >= 100) driverOff();
  if (motion == SETTLING && millis() - motionMs >= 450) {
    if (slot) slot = slot % SLOTS + 1;
    motion = REST;
    forgetSample();
    if (slot) Serial.printf("STOPPED slot=%d, wait for BASE\n", slot);
    else Serial.println("JOG DONE - verify alignment, then H 1..8");
  }
}

// 白底贴近时反射强，光电三极管把 GPIO1 拉低。中间区间不作判断。
void sensePacket() {
  if (motion != REST || slot == 0 || millis() - sampled < 25) return;
  sampled = millis();
  int raw = analogRead(EYE);
  int v = raw <= FULL_MAX ? LOADED : (raw >= EMPTY_MIN ? VACANT : UNKNOWN);
  if (v != candidate) {
    candidate = v;
    since = sampled;
  }
  if (v == UNKNOWN || v == stable || sampled - since < STABLE_MS) return;
  if (stable == UNKNOWN) {                // 第一笔只作基准，不记取药或补药
    Serial.printf("BASE slot=%d %s\n", slot, v == LOADED ? "FULL" : "EMPTY");
  } else if (v == VACANT) {
    Serial.printf("TAKEN slot=%d\n", slot);
    pending = false;                     // 只有同格从有到空才消除取药提醒
  } else {
    Serial.printf("REFILL slot=%d\n", slot);
  }
  stable = v;
}

void onAlarm() {
  if (pending || motion != REST) {       // 上次未处理，禁止自动换掉当前格
    conflict = true;
    running = false;
    Serial.println("HOLD - check packets, then STOP and reset time");
    return;
  }
  pending = true;
  motion = WARNING;
  motionMs = millis();
  Serial.println("DUE - hands clear, moving in 2s");
}

void serviceClock() {
  // 无网络和 RTC。只在时钟跨入整分时匹配一次，午夜回绕。
  while (running && millis() - clockMs >= 1000) {
    clockMs += 1000;
    secondsToday = (secondsToday + 1) % 86400;
    if (secondsToday % 60 == 0) {
      for (int minuteOfDay : DAILY) {
        if (int(secondsToday / 60) == minuteOfDay) {
          onAlarm();
          break;
        }
      }
    }
  }
}

void signalState() {
  uint32_t t = millis() % 2000;
  if (conflict) signals(t % 500 < 250, t < 180 || (t >= 400 && t < 580));
  else if (motion == WARNING) signals(true, (millis() - motionMs) % 1000 < 180);
  else if (motion != REST) signals(t % 250 < 125, false);
  else if (!pending) signals(false, false);
  else if (stable == LOADED) signals(true, t < 180);
  else signals(t < 1000, t < 150 || (t >= 300 && t < 450)); // 空格或未稳定
}

void command(const char *s) {
  int h, m, sec, n;
  char extra;
  if (!strcmp(s, "S")) {
    Serial.printf("%s %02u:%02u:%02u slot=%d raw=%d stable=%d pending=%d motion=%d\n",
      conflict ? "HOLD" : (running ? "RUN" : "PAUSE"), unsigned(secondsToday / 3600),
      unsigned(secondsToday / 60 % 60), unsigned(secondsToday % 60), slot,
      motion == REST ? analogRead(EYE) : -1, stable, int(pending), int(motion));
  } else if (!strcmp(s, "STOP")) {
    if (motion == TURNING || motion == SETTLING) slot = 0;
    driverOff();
    motion = REST;
    pending = conflict = running = false;
    forgetSample();
    Serial.printf("PAUSE slot=%d, verify alignment\n", slot);
  } else if (running || conflict || motion != REST) {
    Serial.println("BUSY - S or STOP only");
  } else if (sscanf(s, "H %d %c", &n, &extra) == 1 && n >= 1 && n <= SLOTS) {
    slot = n;                            // 人工对准后登记当前格，不会驱动电机
    forgetSample();
    Serial.printf("SET slot=%d\n", slot);
  } else if (sscanf(s, "J %d %c", &n, &extra) == 1 && n && n >= -PER_SLOT && n <= PER_SLOT) {
    slot = 0;
    beginTurn(n);                        // 仅调试点动，结束后须重新 H
  } else if (!strcmp(s, "N") && slot) {
    nextSlot();                          // 暂停模式逐格装填
  } else if (sscanf(s, "T %d:%d:%d %c", &h, &m, &sec, &extra) == 3 && slot &&
             h >= 0 && h < 24 && m >= 0 && m < 60 && sec >= 0 && sec < 60) {
    secondsToday = h * 3600 + m * 60 + sec;
    clockMs = millis();
    running = true;
    Serial.println("RUN - next alarm advances one slot");
  } else {
    Serial.println("Use S | STOP | J 16 | H 8 | N | T 07:59:50");
  }
}

void readConsole() {
  static char buf[40];
  static size_t len = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (len && len < sizeof(buf)) {
        buf[len] = 0;
        command(buf);
      }
      len = 0;
    } else if (len < sizeof(buf)) buf[len++] = c; // 丢弃超长的一行
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);            // 先禁止输出，再设置方向、细分和唤醒
  const uint8_t pins[] = {DIR_PIN, STEP_PIN, SLEEP_PIN, RESET_PIN, M2_PIN, M1_PIN, M0_PIN};
  for (uint8_t pin : pins) pinMode(pin, OUTPUT);
  digitalWrite(STEP_PIN, LOW);
  digitalWrite(DIR_PIN, HIGH);
  digitalWrite(M2_PIN, HIGH);            // M2 M1 M0 = 1 0 0，1/16 细分
  digitalWrite(M1_PIN, LOW);
  digitalWrite(M0_PIN, LOW);
  digitalWrite(RESET_PIN, HIGH);
  digitalWrite(SLEEP_PIN, HIGH);
  delay(3);                              // 等待唤醒，超过 1.7 ms
  pinMode(LAMP, OUTPUT);
  pinMode(BEEP, OUTPUT);
  signals(false, false);
  pinMode(EYE, INPUT);
  analogReadResolution(12);
  Serial.println("PAUSE - align, H 8, then T 07:59:50. Use S for ADC.");
}

void loop() {
  readConsole();
  serviceClock();
  serviceMotor();
  sensePacket();
  signalState();
  delay(1);
}
