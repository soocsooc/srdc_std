// Copyright 2025 RT Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "pico_common.h"

hw_timer_t * g_timer0 = NULL;

portMUX_TYPE g_timer_mux = portMUX_INITIALIZER_UNLOCKED;

// 実行中のコア番号(調整モード6で表示)。センサタスクとタイマー割り込みが同じコアかを確認する
volatile int g_core_timer0 = -1;
volatile int g_core_sensor = -1;

// 1kHzの走行制御タイマー割り込み。controlInterrupt()で速度と壁制御を更新する
void IRAM_ATTR onTimer0(void)
{
  g_core_timer0 = xPortGetCoreID();
  portENTER_CRITICAL_ISR(&g_timer_mux);
  controlInterrupt();
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

void controlInterruptStart(void) { timerStart(g_timer0); }
void controlInterruptStop(void) { timerStop(g_timer0); }

// --- センサ計測タスク(core1) ------------------------------------------------
// WiFi(core0)とは別のコアで動かす。タスクが待機から戻った直後は読むタイミングがずれやすいため、1回目は
// SLEDを使わない電池電圧の処理にする(sensor.cppのcnt==0、STEP8_GUIDE.md §7)
#define SENSOR_TASK_CORE 1
#define SENSOR_TASK_PRIORITY 20  // loopTask(1)/AsyncTCP(<=10)より上、WiFi内部より下
#define SENSOR_TASK_STACK 4096

static TaskHandle_t g_sensor_task = NULL;
static volatile bool g_sensor_run = true;     // false でセンサ読みを一時停止
static volatile bool g_sensor_paused = false;  // タスクが停止点に到達したら true

static void sensorTask(void * arg)
{
  (void)arg;
  g_core_sensor = xPortGetCoreID();
  TickType_t last = xTaskGetTickCount();
  for (;;) {
    if (g_sensor_run) {
      g_sensor_paused = false;
      // g_sensor.interrupt(): cnt 0(電池、SLEDなし)->3(左)で1巡(sensor.cpp参照)
      for (int i = 0; i < 4; i++) {
        sensorInterrupt();
      }
    } else {
      g_sensor_paused = true;
    }
    vTaskDelayUntil(&last, 1);  // 1ms 周期 (FreeRTOS tick = 1ms)
  }
}

static void stepperTimerStart(void);
static void stepperTimerStop(void);

void sensorInterruptStart(void)
{
  g_sensor_run = true;
  stepperTimerStart();
}

void sensorInterruptStop(void)
{
  // Flash 書き込み等の前に呼ばれる。進行中の 1 サイクル完了を待って停止する
  // Flash書き込み中はキャッシュが止まるため、パルス生成のタイマーも止める
  g_sensor_run = false;
  for (int i = 0; i < 10 && !g_sensor_paused; i++) delay(1);
  stepperTimerStop();
}

// --- ステッピングモータのパルス生成 (EIC4311/SLA7078互換) ---------------------
// 左右のタイマー割り込みでCLOCKにパルスを出し、パルス数を数える
// 周期は次のパルスで反映されるため、速度の変更は最大1パルス分遅れる
#define STEP_TIMER_HZ 2000000
#define STEP_HZ_MIN 30  // 周期の上限(約33ms)。これより遅いと速度の変更が反映されるまで待たされる

static hw_timer_t * g_timer2 = NULL;  // 右モータ
static hw_timer_t * g_timer3 = NULL;  // 左モータ
static volatile bool g_motor_move = false;
static volatile unsigned short g_step_hz_r = STEP_HZ_MIN;
static volatile unsigned short g_step_hz_l = STEP_HZ_MIN;
static volatile int g_step_r = 0, g_step_l = 0;          // 前進方向を正とする符号付きパルス数
static volatile int g_step_base_r = 0, g_step_base_l = 0;  // stepperCounterClear()で消したパルス数の合計
static volatile int g_step_sign_r = 1, g_step_sign_l = 1;  // 現在の回転方向(+1:前進、-1:後退)

static inline void IRAM_ATTR clockPulse(uint8_t pin)
{
  digitalWrite(pin, HIGH);
  for (int i = 0; i < 100; i++) {
    asm("nop \n");
  }
  digitalWrite(pin, LOW);
}

void IRAM_ATTR isrR(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  if (g_motor_move) {
    timerAlarm(g_timer2, STEP_TIMER_HZ / g_step_hz_r, true, 0);
    clockPulse(CLOCK_R);
    g_step_r += g_step_sign_r;
  }
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

void IRAM_ATTR isrL(void)
{
  portENTER_CRITICAL_ISR(&g_timer_mux);
  if (g_motor_move) {
    timerAlarm(g_timer3, STEP_TIMER_HZ / g_step_hz_l, true, 0);
    clockPulse(CLOCK_L);
    g_step_l += g_step_sign_l;
  }
  portEXIT_CRITICAL_ISR(&g_timer_mux);
}

static void stepperTimerStart(void)
{
  timerStart(g_timer2);
  timerStart(g_timer3);
}

static void stepperTimerStop(void)
{
  timerStop(g_timer2);
  timerStop(g_timer3);
}

static unsigned short stepHzClamp(double hz)
{
  hz = fabs(hz);
  if (hz < STEP_HZ_MIN) return STEP_HZ_MIN;
  if (hz > 65535.0) return 65535;
  return (unsigned short)hz;
}

void stepperDirSet(bool forward_l, bool forward_r)
{
  portENTER_CRITICAL(&g_timer_mux);
  digitalWrite(CW_L, forward_l ? CW_L_FORWARD : !CW_L_FORWARD);
  digitalWrite(CW_R, forward_r ? CW_R_FORWARD : !CW_R_FORWARD);
  g_step_sign_l = forward_l ? 1 : -1;
  g_step_sign_r = forward_r ? 1 : -1;
  portEXIT_CRITICAL(&g_timer_mux);
}

// 左右のパルス周波数[Hz]を設定し、パルス出力を始める
void stepperHzSet(double hz_l, double hz_r)
{
  g_step_hz_l = stepHzClamp(hz_l);
  g_step_hz_r = stepHzClamp(hz_r);
  g_motor_move = true;
}

void stepperStop(void) { g_motor_move = false; }

void stepperCounterClear(void)
{
  portENTER_CRITICAL(&g_timer_mux);
  g_step_base_l += g_step_l;
  g_step_base_r += g_step_r;
  g_step_l = 0;
  g_step_r = 0;
  portEXIT_CRITICAL(&g_timer_mux);
}

void stepperCounterGet(int * l, int * r)
{
  portENTER_CRITICAL(&g_timer_mux);
  *l = g_step_l;
  *r = g_step_r;
  portEXIT_CRITICAL(&g_timer_mux);
}

// 起動からの符号付きパルス数(stepperCounterClear()で消えない)。走行ログ(log.cpp)が使う。
// 制御割り込みの中(logSample())からも呼ぶ。割り込みはg_timer_muxを持っているが、クリティカルセクションは
// 同じコアで入れ子にできる
void stepperTotalGet(int * l, int * r)
{
  portENTER_CRITICAL(&g_timer_mux);
  *l = g_step_base_l + g_step_l;
  *r = g_step_base_r + g_step_r;
  portEXIT_CRITICAL(&g_timer_mux);
}

// 制御割り込みの中(logSample())から呼ぶので、排他はしない
bool stepperMoving(int * sign_l, int * sign_r)
{
  *sign_l = g_step_sign_l;
  *sign_r = g_step_sign_r;
  return g_motor_move;
}

// GPIO、タイマー、シリアル通信を初期化
void deviceInit(void)
{
  pinMode(LED0, OUTPUT);
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  pinMode(LED3, OUTPUT);
  ledSet(0);

  pinMode(SW1, INPUT_PULLUP);
  pinMode(SW2, INPUT_PULLUP);

  ledcAttach(BUZZER, 440, 10);
  ledcWrite(BUZZER, 1024);

  pinMode(SLED_F, OUTPUT);
  pinMode(SLED_R, OUTPUT);
  pinMode(SLED_L, OUTPUT);
  digitalWrite(SLED_F, LOW);
  digitalWrite(SLED_R, LOW);
  digitalWrite(SLED_L, LOW);

  pinMode(MOTOR_EN, OUTPUT);
  digitalWrite(MOTOR_EN, LOW);  // モータドライバをSLEEPにする
  pinMode(CW_R, OUTPUT);
  pinMode(CW_L, OUTPUT);
  pinMode(CLOCK_R, OUTPUT);
  pinMode(CLOCK_L, OUTPUT);
  digitalWrite(CLOCK_R, LOW);
  digitalWrite(CLOCK_L, LOW);
  stepperDirSet(true, true);

  g_timer0 = timerBegin(1000000);
  timerAttachInterrupt(g_timer0, &onTimer0);
  timerAlarm(g_timer0, 1000, true, 0);
  timerStart(g_timer0);

  g_timer2 = timerBegin(STEP_TIMER_HZ);
  timerAttachInterrupt(g_timer2, &isrR);
  timerAlarm(g_timer2, STEP_TIMER_HZ / STEP_HZ_MIN, true, 0);
  timerStart(g_timer2);

  g_timer3 = timerBegin(STEP_TIMER_HZ);
  timerAttachInterrupt(g_timer3, &isrL);
  timerAlarm(g_timer3, STEP_TIMER_HZ / STEP_HZ_MIN, true, 0);
  timerStart(g_timer3);

  // センサ計測はcore1のタスクで実行する
  xTaskCreatePinnedToCore(
    sensorTask, "sensorTask", SENSOR_TASK_STACK, NULL, SENSOR_TASK_PRIORITY, &g_sensor_task,
    SENSOR_TASK_CORE);

  Serial.begin(115200);
}

// dataの下位4ビットをLED0〜3に表示する(ビットが1なら点灯)
void ledSet(unsigned char data)
{
  digitalWrite(LED0, (data & 0x01) ? LED_ON : LED_OFF);
  digitalWrite(LED1, (data & 0x02) ? LED_ON : LED_OFF);
  digitalWrite(LED2, (data & 0x04) ? LED_ON : LED_OFF);
  digitalWrite(LED3, (data & 0x08) ? LED_ON : LED_OFF);
}

// 判定した壁をLEDに表示する(左:0b1000, 前:0b0110, 右:0b0001の論理和)
void ledWallShow(bool wall_l, bool wall_f, bool wall_r)
{
  ledSet((wall_l ? 0b1000 : 0) | (wall_f ? 0b0110 : 0) | (wall_r ? 0b0001 : 0));
}

// ブザーを指定周波数で鳴らす
void buzzerEnable(short f) { ledcWriteTone(BUZZER, f); }

void buzzerDisable(void)
{
  ledcWrite(BUZZER, 1024);  // デューティ100%にして音を止める
}

// パルス出力はスリープ中も止まらないため、有効・無効のどちらでも止めておく。止めないと、
// 走行の途中で抜けたモードのパルスが残り、次に有効にした瞬間にモータが回り出す
void motorEnable(void)
{
  stepperStop();
  digitalWrite(MOTOR_EN, HIGH);  // モータドライバを有効にする
}

void motorDisable(void)
{
  stepperStop();
  digitalWrite(MOTOR_EN, LOW);  // モータドライバをSLEEPにする
}

// どちらかのスイッチが押されていればtrue。離されるのを待たないので、走行中の停止の判定に使う。
// 止めた後にswitchGet()を呼んで離されるのを待つ
bool switchPressed(void) { return (digitalRead(SW1) == LOW) || (digitalRead(SW2) == LOW); }

// 押されたスイッチを取得し、離されるまで待つ。SW1=SW_RM(次)、SW2=SW_CM(決定)
unsigned char switchGet(void)
{
  unsigned char ret = 0;
  if (digitalRead(SW1) == LOW) {
    do {
      delay(20);
    } while (digitalRead(SW1) == LOW);
    ret |= SW_RM;
  }
  if (digitalRead(SW2) == LOW) {
    do {
      delay(20);
    } while (digitalRead(SW2) == LOW);
    ret |= SW_CM;
  }
  return ret;
}

// SLEDを点灯し、SLED_SETTLE_US待ってからanalogRead()する。点灯からAD変換が終わるまでが
// SLED_WINDOW_MAX_USを超えたらSENSOR_SAMPLE_BADを返し、呼び出し側で捨てる(STEP8_GUIDE.md §7)
// その時間の最大値はch(0=前 1=右 2=左)ごとにg_sensor.sled_on_us_max(_all)へ記録する。
// 点灯前に消灯時の値を読み、点灯時の値から引く(設計メモ §15)
static unsigned short sledRead(uint8_t sled_pin, uint8_t adc_pin, unsigned char ch)
{
  const unsigned short off = analogRead(adc_pin);
  g_sensor.ambient[ch] = off;
  digitalWrite(sled_pin, HIGH);
  uint32_t t0 = micros();
  delayMicroseconds(SLED_SETTLE_US);
  unsigned short tmp = analogRead(adc_pin);
  uint32_t on_us = micros() - t0;
  digitalWrite(sled_pin, LOW);

  const unsigned short us = (on_us > 0xFFFF) ? 0xFFFF : (unsigned short)on_us;
  if (us > g_sensor.sled_on_us_max[ch]) g_sensor.sled_on_us_max[ch] = us;
  if (us > g_sensor.sled_on_us_max_all[ch]) g_sensor.sled_on_us_max_all[ch] = us;
  if (on_us > SLED_WINDOW_MAX_US) return SENSOR_SAMPLE_BAD;
  return (tmp > off) ? (unsigned short)(tmp - off) : 0;
}

unsigned short sensorGetR(void) { return sledRead(SLED_R, AD_R, 1); }
unsigned short sensorGetL(void) { return sledRead(SLED_L, AD_L, 2); }
unsigned short sensorGetF(void) { return sledRead(SLED_F, AD_F, 0); }

// 電池電圧[mV]を返す。51kと10kの分圧を戻して計算する
short batteryVoltGet(void) { return (double)analogReadMilliVolts(AD_BATT) / 10.0 * (10.0 + 51.0); }
