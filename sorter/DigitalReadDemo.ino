// =====================================================
// DRV8825 + ESP32-S2 / Lolin S2 mini  裸电机测试程序
//
// 接线按地火创客教程：
// DIR=2, STEP=3, SLP=4, RST=5, M2=6, M1=7, M0=8, EN=9
//
// 当前设置：1/16 细分
// 串口：115200，行尾 Newline
//
// 上电不自动转。发送：
//   3200     正转 3200 脉冲
//   -3200    反转 3200 脉冲
//   6400     正转 6400 脉冲
//   -6400    反转 6400 脉冲
//
// 如果你实际用的是 TMC2208，不要烧这段！
// =====================================================

const int DIR_PIN  = 2;
const int STEP_PIN = 3;
const int SLP_PIN  = 4;
const int RST_PIN  = 5;
const int M2_PIN   = 6;
const int M1_PIN   = 7;
const int M0_PIN   = 8;
const int EN_PIN   = 9;

// 正常段脉冲间隔：500us高 + 500us低 = 1kHz
// 3200脉冲大约需要 3.2 秒
const unsigned int HALF_US = 500;

// 缓启缓停用的步数
const long RAMP_STEPS = 200;

void stepPulse(unsigned int us) {
  digitalWrite(STEP_PIN, HIGH);
  delayMicroseconds(us);
  digitalWrite(STEP_PIN, LOW);
  delayMicroseconds(us);
}

// steps > 0：按教程约定的方向
// steps < 0：反方向
void motorMove(long steps) {
  digitalWrite(DIR_PIN, steps >= 0 ? HIGH : LOW);
  delayMicroseconds(20);

  long n = (steps < 0) ? -steps : steps;

  for (long i = 0; i < n; i++) {
    // 距离起点、终点哪一个更近
    long edge = (i < (n - 1 - i)) ? i : (n - 1 - i);

    unsigned int us = HALF_US;

    // 启动和停止各做一小段缓速
    if (edge < RAMP_STEPS) {
      unsigned int slowUs = HALF_US * 4; // 2000us
      us = slowUs - (slowUs - HALF_US) * edge / RAMP_STEPS;
    }

    stepPulse(us);
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(STEP_PIN, OUTPUT);
  pinMode(DIR_PIN,  OUTPUT);
  pinMode(SLP_PIN,  OUTPUT);
  pinMode(RST_PIN,  OUTPUT);
  pinMode(M2_PIN,   OUTPUT);
  pinMode(M1_PIN,   OUTPUT);
  pinMode(M0_PIN,   OUTPUT);
  pinMode(EN_PIN,   OUTPUT);

  digitalWrite(STEP_PIN, LOW);

  // DRV8825 必须把 SLP、RST 拉高
  digitalWrite(SLP_PIN, HIGH);
  digitalWrite(RST_PIN, HIGH);

  // EN 低电平使能
  digitalWrite(EN_PIN, LOW);

  // DRV8825 的 1/16 细分：
  // M2 = HIGH, M1 = LOW, M0 = LOW
  digitalWrite(M2_PIN, HIGH);
  digitalWrite(M1_PIN, LOW);
  digitalWrite(M0_PIN, LOW);

  delay(500);

  Serial.println("DRV8825 ready, 1/16 microstep");
  Serial.println("Send 3200 or -3200, then wait for done.");
  Serial.println("0.9deg motor: send 6400 for one full turn.");
}

String cmd = "";

void loop() {
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      cmd.trim();

      if (cmd.length() > 0) {
        long n = cmd.toInt();
        cmd = "";

        if (n != 0) {
          Serial.print("move ");
          Serial.println(n);

          motorMove(n);

          Serial.println("done");
        }
      }
    } else {
      cmd += c;
    }
  }
}