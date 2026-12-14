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

// 走行ログの記録・保存・出力(設計メモ §16)

#include "pico_common.h"

// 1件の記録(16バイト)。/log.binにもこの形のまま書く
typedef struct
{
  uint16_t t;        // logStart()からの時間[LOG_PERIOD_MS単位]。65536で0へ戻る(出力時に補う)
  int16_t speed;     // 並進速度の指令[mm/s]
  int16_t speed_l;   // 左右の速度の指令[mm/s]。後退は負
  int16_t speed_r;
  uint16_t sen_f;    // センサ値
  uint16_t sen_r;
  uint16_t sen_l;
  uint8_t pos;       // 地図上の位置。下位4ビットがx、上位4ビットがy
  uint8_t flags;     // LOG_FLAG_*
} t_log_record;
static_assert(sizeof(t_log_record) == 16, "t_log_record must be 16 bytes");

#define LOG_FLAG_DIR_MASK 0x03   // 地図上の向き(t_global_direction)
#define LOG_FLAG_WALL_CTRL 0x04  // 壁制御が有効
#define LOG_FLAG_TURN 0x08       // スラローム旋回中
#define LOG_FLAG_CTRL_R 0x10     // 右壁を制御に使っている
#define LOG_FLAG_CTRL_L 0x20
#define LOG_FLAG_DIP_R 0x40      // 右センサが柱による落ち込み中(設計メモ §14)
#define LOG_FLAG_DIP_L 0x80

// /log.binの先頭に書く情報
typedef struct
{
  uint32_t magic;
  uint16_t record_size;
  uint16_t period_ms;
  int32_t mode;
  uint32_t count;  // ファイルにある記録の件数
} t_log_header;

#define LOG_MAGIC 0x31474F4CUL  // "LOG1"
static const char * const LOG_FILE = "/log.bin";

// 記録はLOG_RECORD_MAX件の輪。満杯になったら古い方から上書きする
static t_log_record * log_buf = nullptr;
static volatile bool log_enabled = false;
static volatile uint32_t log_head = 0;   // 次に書く位置
static volatile uint32_t log_total = 0;  // logStart()から記録した件数
static int log_mode = 0;
static uint32_t log_start_ms = 0;
static volatile uint32_t log_last_ms = 0;

static uint32_t logCount(void)
{
  const uint32_t total = log_total;
  return min(total, (uint32_t)LOG_RECORD_MAX);
}
// いちばん古い記録の位置
static uint32_t logFirst(void) { return (log_total > LOG_RECORD_MAX) ? log_head : 0; }

void logInit(void)
{
  log_buf = (t_log_record *)malloc(sizeof(t_log_record) * LOG_RECORD_MAX);
  if (log_buf == nullptr) Serial.println("log: no memory (logging disabled)");
}

void logStart(int mode)
{
  if (log_buf == nullptr) return;
  log_enabled = false;
  log_head = 0;
  log_total = 0;
  log_mode = mode;
  log_start_ms = millis();
  log_last_ms = log_start_ms - LOG_PERIOD_MS;
  log_enabled = true;
}

void logSample(double speed, double speed_l, double speed_r, bool wall_ctrl, bool turn)
{
  if (!log_enabled) return;
  int sign_l, sign_r;
  if (!stepperMoving(&sign_l, &sign_r)) return;
  const uint32_t now = millis();
  if ((now - log_last_ms) < LOG_PERIOD_MS) return;
  log_last_ms = now;

  t_log_record & r = log_buf[log_head];
  r.t = (uint16_t)((now - log_start_ms) / LOG_PERIOD_MS);
  r.speed = (int16_t)speed;
  r.speed_l = (int16_t)(speed_l * sign_l);
  r.speed_r = (int16_t)(speed_r * sign_r);
  r.sen_f = (uint16_t)g_sensor.sen_f.value;
  r.sen_r = (uint16_t)g_sensor.sen_r.value;
  r.sen_l = (uint16_t)g_sensor.sen_l.value;
  r.pos = (uint8_t)((g_map.mypos.x & 0x0F) | ((g_map.mypos.y & 0x0F) << 4));
  r.flags = (uint8_t)(
    ((int)g_map.mypos.dir & LOG_FLAG_DIR_MASK) | (wall_ctrl ? LOG_FLAG_WALL_CTRL : 0) |
    (turn ? LOG_FLAG_TURN : 0) | (g_sensor.sen_r.is_control ? LOG_FLAG_CTRL_R : 0) |
    (g_sensor.sen_l.is_control ? LOG_FLAG_CTRL_L : 0) | (g_sensor.sen_r.is_dip ? LOG_FLAG_DIP_R : 0) |
    (g_sensor.sen_l.is_dip ? LOG_FLAG_DIP_L : 0));

  log_head = (log_head + 1) % LOG_RECORD_MAX;
  log_total = log_total + 1;
}

// 記録を古い順に/log.binへ書く
static void logWrite(void)
{
  const uint32_t count = logCount(), first = logFirst();
  const t_log_header h = {LOG_MAGIC, sizeof(t_log_record), LOG_PERIOD_MS, log_mode, count};

  // Flashを読み書きする間は割り込みを止める
  controlInterruptStop();
  sensorInterruptStop();
  delay(10);

  File file = SPIFFS.open(LOG_FILE, FILE_WRITE);
  if (!file) {
    Serial.println("log: failed to open file for writing");
  } else {
    const uint32_t n1 = min(count, (uint32_t)LOG_RECORD_MAX - first);  // firstから配列の終わりまで
    size_t done = file.write((const uint8_t *)&h, sizeof(h));
    done += file.write((const uint8_t *)&log_buf[first], n1 * sizeof(t_log_record));
    done += file.write((const uint8_t *)&log_buf[0], (count - n1) * sizeof(t_log_record));
    file.close();
    if (done != sizeof(h) + count * sizeof(t_log_record)) Serial.println("log: write failed");
  }

  controlInterruptStart();
  sensorInterruptStart();
}

// /log.binを読み、走行直後と同じ状態にする。読めなければ記録なしのまま
static void logRead(void)
{
  t_log_header h;

  controlInterruptStop();
  sensorInterruptStop();
  delay(10);

  File file = SPIFFS.open(LOG_FILE, FILE_READ);
  if (file && !file.isDirectory()) {
    // 記録の形や間隔(LOG_PERIOD_MS)、件数の上限が今のビルドと違うファイルは読まない
    const bool ok = (file.read((uint8_t *)&h, sizeof(h)) == sizeof(h)) && (h.magic == LOG_MAGIC) &&
                    (h.record_size == sizeof(t_log_record)) && (h.period_ms == LOG_PERIOD_MS) &&
                    (h.count <= LOG_RECORD_MAX) &&
                    (file.read((uint8_t *)log_buf, h.count * sizeof(t_log_record)) ==
                     h.count * sizeof(t_log_record));
    if (ok) {
      // ファイルには古い順に並んでいる
      log_mode = h.mode;
      log_total = h.count;
      log_head = h.count % LOG_RECORD_MAX;
    }
  }
  if (file) file.close();

  controlInterruptStart();
  sensorInterruptStart();
}

void logStop(void)
{
  if (!log_enabled) return;
  log_enabled = false;
  if (log_total == 0) return;  // 走らなかったモードでは、前に保存したログを残す
  logWrite();
}

// 記録をCSVで出力する。「# log begin」と「# log end」の行の間が、見出し1行とデータ。
// 出力の途中でスイッチを押すと打ち切る
void logPrint(void)
{
  if (log_buf == nullptr) {
    Serial.println("# log: no memory");
    return;
  }
  log_enabled = false;
  if (log_total == 0) logRead();
  const uint32_t count = logCount(), first = logFirst();
  if (count == 0) {
    Serial.println("# log: empty");
    return;
  }

  // modeは走行モードの番号。調整モードはLOG_MODE_ADJUSTを足した値
  Serial.printf(
    "# log begin mode=%d period_ms=%d records=%lu\r\n", log_mode, LOG_PERIOD_MS,
    (unsigned long)count);
  Serial.println(
    "t_ms,speed,speed_l,speed_r,sen_f,sen_r,sen_l,x,y,dir,wall_ctrl,turn,ctrl_r,ctrl_l,dip_r,dip_l");

  uint32_t t_high = 0;  // tが0へ戻った回数×65536
  uint16_t t_prev = 0;
  bool aborted = false;
  for (uint32_t i = 0; i < count; i++) {
    const t_log_record & r = log_buf[(first + i) % LOG_RECORD_MAX];
    if (r.t < t_prev) t_high += 0x10000UL;
    t_prev = r.t;
    Serial.printf(
      "%lu,%d,%d,%d,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d\r\n",
      (unsigned long)((t_high + r.t) * LOG_PERIOD_MS), r.speed, r.speed_l, r.speed_r, r.sen_f,
      r.sen_r, r.sen_l, r.pos & 0x0F, r.pos >> 4, r.flags & LOG_FLAG_DIR_MASK,
      (r.flags & LOG_FLAG_WALL_CTRL) ? 1 : 0, (r.flags & LOG_FLAG_TURN) ? 1 : 0,
      (r.flags & LOG_FLAG_CTRL_R) ? 1 : 0, (r.flags & LOG_FLAG_CTRL_L) ? 1 : 0,
      (r.flags & LOG_FLAG_DIP_R) ? 1 : 0, (r.flags & LOG_FLAG_DIP_L) ? 1 : 0);
    if (((i & 0x3F) == 0) && switchPressed()) {
      aborted = true;
      break;
    }
  }
  Serial.println(aborted ? "# log aborted" : "# log end");
  if (aborted) switchGet();  // スイッチが離されるのを待つ
}
