// 芯分台 S2Single｜LOLIN S2 Mini，USB CDC On Boot = Enabled，串口 115200 / New Line。
// 单点手按版。GPIO16 与 GND 接已测通的常开微动开关，固定在转盘外。接线不变。
// 每次开机手动对齐标线。串口 arm 确认对齐并进入标定。用已知良品记录唯一检测位 p，再记录两个出口 ok、ng，回零后 save。
// 同一检测位 RAW=0 遮光为良品，RAW=1 透光为不良品。每次只放一件，空窗也会被送往不良口。
// 保存后脱机操作。核对标线，长按约 2 秒松开使能。再次核对后短按启动。
// 确认已落入正确盒子，再短按计数、按步数返回。每次回位都须人工检查。
// 本版没有物理位置反馈或落盒传感器。POS 是累计指令步数，不能发现打滑、失步。
// 运动中按微动开关、板载 0 或发 x 可请求软件停止。卡住立即切断电机电源。
// 上电不按住板载 0。停止后先排查、断电对线。不要带电拔插电机线。
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <string.h>
#include <stdlib.h>
#if !defined(CONFIG_IDF_TARGET_ESP32S2)
#error "Select LOLIN S2 Mini"
#endif

// 保留已经验证的 DRV8825 接线、细分及脉冲速度。
const int DIR_PIN=2, STEP_PIN=3, SLP_PIN=4, RST_PIN=5;
const int M2_PIN=6, M1_PIN=7, M0_PIN=8, EN_PIN=9;
const int SENSOR=18, OLED_SDA=33, OLED_SCL=35;
const int KEY_PIN=16, STOP_PIN=0; // 已接好的微动开关负责操作，板载 0 只用于软件停止
const int CLEAR_RAW=1, BLOCK_RAW=0; // GPIO18 实测。仅在检测位以遮光判良品、透光判不良品。
const uint32_t ARM_MS=1200;
const uint32_t CONFIG_ID=0x53325301UL;
struct Route {
  uint32_t id;
  int32_t p, ok, ng;
  int32_t forward;
};
Route saved={}, teach={};
bool haveRoute=false, positiveHigh=true;
long pos=0;
unsigned long good=0, bad=0;
enum State { LOCKED, JOGGING, READY, WAIT_OK, WAIT_NG, FAILED };
State state=LOCKED;
uint8_t address=0;
bool oledOK=false;
const char* failure="";
bool dirty=true, needRelease=true;
bool keySample=false, keyStable=false;
uint32_t keySince=0, downAt=0;
char inputLine[40];
size_t inputUsed=0;
bool discardLine=false;
int lastKey=-1, lastStop=-1, lastR=-1;
uint32_t lastDraw=0;

bool keyNow(){ return digitalRead(KEY_PIN)==LOW; }
bool stopNow(){ return digitalRead(STOP_PIN)==LOW; }
int stablePin(int pin){
  int v=digitalRead(pin);
  for(int i=0;i<8;i++){
    delay(4);
    if(digitalRead(pin)!=v) return -1;
  }
  return v;
}
void motorOff(){
  digitalWrite(STEP_PIN,LOW);
  digitalWrite(EN_PIN,HIGH);
  digitalWrite(RST_PIN,LOW);
  digitalWrite(SLP_PIN,LOW);
}
void initMotor(){
  pinMode(SLP_PIN,OUTPUT); digitalWrite(SLP_PIN,LOW);
  pinMode(RST_PIN,OUTPUT); digitalWrite(RST_PIN,LOW);
  pinMode(EN_PIN,OUTPUT); digitalWrite(EN_PIN,HIGH);
  pinMode(STEP_PIN,OUTPUT); digitalWrite(STEP_PIN,LOW);
  pinMode(DIR_PIN,OUTPUT); digitalWrite(DIR_PIN,LOW);
  pinMode(M2_PIN,OUTPUT); digitalWrite(M2_PIN,HIGH);
  pinMode(M1_PIN,OUTPUT); digitalWrite(M1_PIN,LOW);
  pinMode(M0_PIN,OUTPUT); digitalWrite(M0_PIN,LOW);
}
void waitRelease(){
  needRelease=true; keySample=keyStable=keyNow(); keySince=millis();
}
void lockUnit(){
  motorOff(); state=LOCKED; failure=""; dirty=true;
  inputUsed=0; pos=0; waitRelease();
}
bool failUnit(const char* reason){
  motorOff(); state=FAILED; failure=reason; dirty=true;
  inputUsed=0; waitRelease();
  if(Serial) Serial.printf("STOP %s  已释放，先断电排查并重新对线。\n",reason);
  return false;
}
bool validRoute(const Route &v){
  // 只接受此 6400 脉冲直驱四窗口结构附近的实测值，拒绝空配置和反向坐标。
  return v.id==CONFIG_ID && (v.forward==0 || v.forward==1) &&
    v.p>=1000 && v.p<=2200 && v.ok>=2600 && v.ok<=3800 &&
    v.ng>=-2200 && v.ng<=-1000;
}
bool loadRoute(){
  Preferences store;
  if(!store.begin("s2single1",true)) return false;
  Route t={};
  bool ok=store.getBytesLength("route")==sizeof(t) &&
          store.getBytes("route",&t,sizeof(t))==sizeof(t) && validRoute(t);
  store.end();
  if(ok) saved=t;
  return ok;
}
bool writeRoute(){
  if(!validRoute(teach)) return false;
  Preferences store;
  if(!store.begin("s2single1",false)) return false;
  bool ok=store.putBytes("route",&teach,sizeof(teach))==sizeof(teach);
  store.end();
  return ok && loadRoute() && memcmp(&saved,&teach,sizeof(teach))==0;
}

// 沿用 C3 和 S2 实物上验证的 128x64 OLED 驱动。
bool sendBytes(uint8_t mode, const uint8_t* data, int n) {
  Wire.beginTransmission(address);
  Wire.write(mode);
  Wire.write(data, n);
  return Wire.endTransmission() == 0;
}

bool startScreen() {
  if (!Wire.begin(OLED_SDA, OLED_SCL, 100000)) return false;
  Wire.setTimeOut(40);
  delay(120);
  for (uint8_t a = 0x3C; a <= 0x3D; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { address = a; break; }
  }
  if (!address) return false;
  const uint8_t initCmd[] = {0xAE,0xD5,0x80,0xA8,63,0xD3,0,0x40,0x8D,0x14,
    0x20,2,0xA1,0xC8,0xDA,0x12,0x81,0x70,0xD9,0xF1,0xDB,0x20,0xA4,0xA6,0xAF};
  return sendBytes(0, initCmd, sizeof(initCmd));
}

// 小字库，每行 5 列，用于直接写屏，不用另装显示库。
const char symbols[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ%.-?";
const uint8_t glyphs[][5] = {
  {0,0,0,0,0},{62,81,73,69,62},{0,66,127,64,0},{98,81,73,73,70},
  {34,65,73,73,54},{24,20,18,127,16},{39,69,69,69,57},{60,74,73,73,48},
  {1,113,9,5,3},{54,73,73,73,54},{6,73,73,41,30},
  {126,9,9,9,126},{127,73,73,73,54},{62,65,65,65,34},{127,65,65,34,28},
  {127,73,73,73,65},{127,9,9,9,1},{62,65,73,73,122},{127,8,8,8,127},
  {0,65,127,65,0},{32,64,65,63,1},{127,8,20,34,65},{127,64,64,64,64},
  {127,2,12,2,127},{127,4,8,16,127},{62,65,65,65,62},{127,9,9,9,6},
  {62,65,81,33,94},{127,9,25,41,70},{38,73,73,73,50},{1,1,127,1,1},
  {63,64,64,64,63},{31,32,64,32,31},{63,64,56,64,63},{99,20,8,20,99},
  {7,8,112,8,7},{97,81,73,69,67},{99,19,8,100,99},{0,96,96,0,0},
  {8,8,8,8,8},{2,1,81,9,6}
};
static_assert(sizeof(glyphs)/5 == sizeof(symbols)-1, "Font size");

bool lineOnScreen(uint8_t row, const char* text) {
  uint8_t line[128] = {};
  for (int i = 0; i < 21 && text[i]; i++) {
    const char* symbol = strchr(symbols, text[i]);
    if (symbol) memcpy(line + 1 + i*6, glyphs[symbol-symbols], 5);
  }
  const uint8_t pos[] = {uint8_t(0xB0 + row), 0x00, 0x10};
  if (!sendBytes(0, pos, 3)) return false;
  for (int i = 0; i < 128; i += 16)
    if (!sendBytes(0x40, line+i, 16)) return false;
  return true;
}

bool paint(const char* title){
  if(!oledOK) return false;
  char b[32],c[44],d[36];
  lastKey=keyNow(); lastStop=stopNow(); lastR=digitalRead(SENSOR); lastDraw=millis();
  snprintf(b,sizeof(b),"KEY %d  RAW %d  STOP %d",lastKey,lastR,lastStop);
  unsigned long all=good+bad;
  snprintf(c,sizeof(c),"OK %lu  NG %lu",good,bad);
  if(all){
    unsigned long rate=(1000UL*good+all/2)/all;
    snprintf(d,sizeof(d),"YIELD %lu.%lu%%",rate/10,rate%10);
  } else strcpy(d,"YIELD --");
  if(state==JOGGING) {
    snprintf(c,sizeof(c),"POS %ld   DIR %s",pos,positiveHigh?"H":"L");
    snprintf(d,sizeof(d),"P%ld OK%ld NG%ld",(long)teach.p,(long)teach.ok,(long)teach.ng);
  } else if(state==WAIT_OK || state==WAIT_NG){
    // 样片已经离开槽口。保留刚才在检测位读到的值，不拿出口的即时读数代替。
    strcpy(b,state==WAIT_OK?"AT P  RAW 0   OK":"AT P  RAW 1   NG");
  } else if(state==FAILED){
    snprintf(b,sizeof(b),"%s",failure);
    strcpy(d,"OFF CHECK RE-ALIGN");
  }
  oledOK=lineOnScreen(0,title) && lineOnScreen(2,b) && lineOnScreen(4,c) && lineOnScreen(6,d);
  if(!oledOK) return failUnit("OLED ERROR");
  return true;
}
void refresh(){
  const char* msg="STOP";
  switch(state){
    case LOCKED: msg=stopNow()?"RELEASE BOARD 0":!haveRoute?"SINGLE USB TEACH":
      digitalRead(SENSOR)!=CLEAR_RAW?"CLEAR SLOT":"ALIGN THEN HOLD 2S"; break;
    case JOGGING: msg="TEACH P OK NG  X STOP"; break;
    case READY: msg="ALIGN LOAD 1 TAP"; break;
    case WAIT_OK: msg="OK DROPPED? PRESS"; break;
    case WAIT_NG: msg="NG DROPPED? PRESS"; break;
    case FAILED: msg="STOP  MOTOR OFF"; break;
  }
  dirty=false;
  paint(msg);
}
void report(){
  if(!Serial) return;
  Serial.printf("SINGLE KEY=%d RAW=%d STOP=%d POS=%ld DIR=%s  OK=%lu NG=%lu\n",
    keyNow(),digitalRead(SENSOR),stopNow(),pos,positiveHigh?"HIGH":"LOW",good,bad);
  if(state==JOGGING)
    Serial.printf("待保存 P=%ld OK=%ld NG=%ld\n",(long)teach.p,(long)teach.ok,(long)teach.ng);
  if(haveRoute) Serial.printf("已存 P=%ld OK=%ld NG=%ld DIR=%ld\n",
    (long)saved.p,(long)saved.ok,(long)saved.ng,(long)saved.forward);
  else Serial.println("尚未保存实测工位，离线动作已锁定。");
  if(state==FAILED) Serial.printf("STOP %s\n",failure);
}

// 一次动作中只接收停止请求，忽略提前发送的后续命令。
bool interrupted(){
  if(stopNow()){ failUnit("BOARD STOP"); return true; }
  if(keyNow()){ failUnit("KEY STOP"); return true; }
  for(int i=0;i<64 && Serial.available()>0;i++){
    int k=Serial.read();
    if(k<0) break;
    discardLine=k!='\n' && k!='\r';
    if(k=='x'||k=='X'){ failUnit("USB STOP"); return true; }
  }
  return false;
}
bool trip(long target,const char* caption){
  if(state==LOCKED || state==FAILED) return false;
  if(target < -2300 || target > 3900) return failUnit("RANGE");
  if(interrupted() || !paint(caption) || interrupted()) return false;
  const int sign=target>pos?1:-1;
  const long count=sign*(target-pos);
  digitalWrite(DIR_PIN, ((sign>0)==positiveHigh)?HIGH:LOW);
  delayMicroseconds(20);
  for(long i=0;i<count;i++){
    if(interrupted()) return false;
    long edge=i<(count-1-i)?i:(count-1-i);
    unsigned int us=edge<200 ? 2000-1500*edge/200 : 500;
    digitalWrite(STEP_PIN,HIGH); delayMicroseconds(us);
    digitalWrite(STEP_PIN,LOW); delayMicroseconds(us);
    pos+=sign;
    if((i&63)==63) delay(1);
  }
  if(interrupted()) return false;
  dirty=true;
  return true;
}
bool enableDrive(bool teaching){
  if(state!=LOCKED || (!teaching && !haveRoute)) return false;
  if(!oledOK || keyNow() || stopNow() || stablePin(SENSOR)!=CLEAR_RAW){
    waitRelease();
    if(Serial) Serial.println("需正常 OLED，接通电机前人工对线。松开两键，KEY=0 RAW=1 STOP=0。");
    return false;
  }
  if(interrupted()) return false;
  positiveHigh=haveRoute?saved.forward!=0:true;
  teach={CONFIG_ID,0,0,0,positiveHigh?1:0};
  pos=0;
  digitalWrite(RST_PIN,HIGH); digitalWrite(SLP_PIN,HIGH); delay(5);
  digitalWrite(EN_PIN,LOW); delay(25);
  if(interrupted()) return false;
  // 操作者主动确认当前为上料位。加电后仍须复核标线。
  state=teaching?JOGGING:READY;
  dirty=true;
  return true;
}
int readStation(){
  for(int i=0;i<50;i++){ if(interrupted()) return -1; delay(5); }
  int one=stablePin(SENSOR),two=stablePin(SENSOR);
  if(interrupted()) return -1;
  if(one<0 || one!=two){ failUnit("RAW UNSTABLE"); return -1; }
  return one;
}
void startPiece(){
  if(state!=READY || !haveRoute) return;
  if(pos!=0){ failUnit("CHECK POS"); return; }
  if(stablePin(SENSOR)!=CLEAR_RAW){ failUnit("SLOT NOT CLEAR"); return; }
  if(!trip(saved.p,"MOVING TO DETECT")) return;
  // 单点判定。停稳后留在同一个位置做消抖，两次采样之间不发脉冲。
  const int sample=readStation();
  if(sample<0) return;
  const bool ok=sample==BLOCK_RAW;
  if(Serial) Serial.printf("检测位 POS=%ld RAW=%d -> %s\n",pos,sample,ok?"OK":"NG");
  if(!trip(ok?saved.ok:saved.ng,ok?"MOVING TO OK":"MOVING TO NG")) return;
  state=ok?WAIT_OK:WAIT_NG;
  waitRelease(); dirty=true;
}
void confirmPiece(){
  if(state!=WAIT_OK && state!=WAIT_NG) return;
  if(stablePin(SENSOR)!=CLEAR_RAW){ failUnit("CHECK DROP"); return; }
  if(interrupted()) return;
  // 操作者已确认落盒。即便之后回程故障，已落盒片仍计入。
  if(state==WAIT_OK) good++; else bad++;
  if(!trip(0,"RETURN BY STEPS")) return;
  if(stablePin(SENSOR)!=CLEAR_RAW){failUnit("CHECK SLOT");return;}
  state=READY; waitRelease(); dirty=true;
}

// 只在停稳后接收标定指令。仅在标定 p 时用已知良品对准遮光中心。分选时该处也允许透光。
void command(char* line){
  if(!strcmp(line,"?")){
    if(Serial) Serial.println("单点版 GPIO16。检测位 RAW=0 良品，RAW=1 不良品。每次手动放一片。人工对线后 arm | 整数点动 | flip 反向 | p 检测位 | ok 良品口 | ng 不良品口 | back 返回 | save 保存 | x 释放");
    report(); return;
  }
  if(!strcmp(line,"x")||!strcmp(line,"X")){
    lockUnit(); if(Serial) Serial.println("已释放。检查后重新对齐上料位。"); return;
  }
  if(!strcmp(line,"arm")){
    if(enableDrive(true)){ Serial.println("标定模式。用一片已知良品，发数字相对点动，遮光中心发 p，良品口发 ok。落盒后 back，空盘反向到不良口发 ng，再 back，对线后 save。POS 0 可 flip。");report(); }
    return;
  }
  if(state!=JOGGING){ Serial.println("只有标定模式接受移动指令。发 ? 查询。"); return; }
  if(!strcmp(line,"flip") && pos==0){
    positiveHigh=!positiveHigh;
    teach={CONFIG_ID,0,0,0,positiveHigh?1:0};
    Serial.println("方向已反转，当前未保存的标记已清空。");
  } else if(!strcmp(line,"back")){
    if(!trip(0,"TEACH RETURN")) return;
  } else if(!strcmp(line,"save")){
    if(pos!=0 || stablePin(SENSOR)!=CLEAR_RAW || !validRoute(teach)){
      Serial.println("保存失败。检查三个标记 p、ok、ng、POS=0、RAW=1。保存前人工核对标线。");report();return;
    }
    motorOff();
    if(!writeRoute()){haveRoute=false; failUnit("SAVE ERROR");return;}
    haveRoute=true;
    lockUnit();
    Serial.println("SAVED 已写入并回读。复核标线，长按外接微动开关约 2 秒松开使能。");
  } else if(!strcmp(line,"p") || !strcmp(line,"ok") || !strcmp(line,"ng")){
    int r=stablePin(SENSOR);
    if(r<0){ Serial.println("读数不稳，未记录。");return; }
    if(!strcmp(line,"p") && pos>=1000 && pos<=2200 && r==BLOCK_RAW) teach.p=pos;
    else if(!strcmp(line,"ok") && pos>=2600 && pos<=3800 && r==CLEAR_RAW) teach.ok=pos;
    else if(!strcmp(line,"ng") && pos>=-2200 && pos<=-1000 && r==CLEAR_RAW) teach.ng=pos;
    else {Serial.println("未记录。p 用已知良品遮光，RAW=0，POS 1000 到 2200。出口 RAW=1，ok 2600 到 3800，ng -2200 到 -1000。");return;}
  } else {
    char* end=nullptr;
    long step=strtol(line,&end,10);
    if(end==line || *end || !step || step>1600 || step < -1600 ||
       pos+step>3900 || pos+step < -2300){
      Serial.println("拒绝指令。每次最多 1600 脉冲，累计范围 -2300 到 3900。");return;
    }
    if(!trip(pos+step,"TEACH MOVE")) return;
  }
  dirty=true;
  report();
}
void readUSB(){
  for(int n=0;n<64 && Serial.available()>0;n++){
    int k=Serial.read();
    if(k<0) return;
    if(k=='x'||k=='X'){
      lockUnit(); discardLine=true;
      if(Serial) Serial.println("已释放，检查后重新对齐。");
      return;
    }
    if(k=='\n'||k=='\r'){
      bool run=!discardLine && inputUsed;
      inputLine[inputUsed]=0; inputUsed=0; discardLine=false;
      if(run){command(inputLine);return;}
    } else if(!discardLine){
      if(k>=32 && k<=126 && inputUsed+1<sizeof(inputLine)) inputLine[inputUsed++]=char(k);
      else {inputUsed=0;discardLine=true;}
    }
  }
}

// 只响应经过消抖的完整按下、释放，长按不会连发。刚上电或运动结束时须先松手。
void readKey(){
  // 绝不把板载 0 算作启动键。停止操作后必须松开并重新按下。
  if(stopNow()){
    if(state!=LOCKED && state!=FAILED) failUnit("BOARD STOP");
    waitRelease();
    return;
  }
  bool now=keyNow();
  uint32_t t=millis();
  if(now!=keySample){ keySample=now; keySince=t; }
  if(t-keySince<35) return;
  if(needRelease){
    if(!now){needRelease=false; keyStable=false;}
    return;
  }
  if(now==keyStable) return;
  keyStable=now;
  dirty=true;
  if(now){downAt=t;return;}
  uint32_t held=t-downAt;
  if(state==FAILED){ if(held>=ARM_MS) lockUnit(); return; }
  if(state==JOGGING){failUnit("KEY STOP");return;}
  if(state==LOCKED){
    if(held>=ARM_MS && haveRoute) enableDrive(false);
    return;
  }
  if(held>=ARM_MS){ lockUnit(); return; }
  if(state==READY) startPiece();
  else if(state==WAIT_OK || state==WAIT_NG) confirmPiece();
}
void setup(){
  initMotor();
  pinMode(SENSOR,INPUT_PULLUP);
  pinMode(KEY_PIN,INPUT_PULLUP);
  pinMode(STOP_PIN,INPUT_PULLUP);
  Serial.begin(115200); // 不等 USB 主机
  haveRoute=loadRoute();
  if(haveRoute) positiveHigh=saved.forward!=0;
  oledOK=startScreen();
  for(int n=1;oledOK && n<8;n+=2) oledOK=lineOnScreen(n,"");
  lockUnit();
  if(!oledOK) failUnit("OLED ERROR");
  refresh();
}
void loop(){
  readUSB();
  readKey();
  if(dirty || (oledOK && (millis()-lastDraw>=1000 ||
    (millis()-lastDraw>=90 && (lastKey!=int(keyNow()) || lastStop!=int(stopNow()) ||
     lastR!=digitalRead(SENSOR)))))) refresh();
  delay(2);
}
