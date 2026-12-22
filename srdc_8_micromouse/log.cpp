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

// 1件の記録(24バイト)。/log.binにもこの形のまま書く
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
  int16_t step_l;    // 前の記録からの左右のパルス数(前進が正)。出力では最初の記録からの合計にする
  int16_t step_r;
  int16_t wall_err;  // 壁制御の誤差(con_wall.error)。壁制御をしていなければ0
  uint8_t turn_f;    // スラロームの旋回の強さ×255。旋回していなければ0
  uint8_t batt;      // 電池電圧[100mV]
} t_log_record;
static_assert(sizeof(t_log_record) == 24, "t_log_record must be 24 bytes");
static_assert(
  LOG_RECORD_MAX % LOG_CHUNK_RECORDS == 0,
  "LOG_RECORD_MAX must be a multiple of LOG_CHUNK_RECORDS");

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

// 記録はlog_capacity件の輪。満杯になったら古い方から上書きする。メモリはLOG_CHUNK_RECORDS件ずつの塊に分けて
// 確保する。ESP32のヒープはいくつかの領域に分かれていて、1つの塊で確保できる大きさは空きの合計よりずっと小さいため
#define LOG_CHUNK_MAX (LOG_RECORD_MAX / LOG_CHUNK_RECORDS)
static t_log_record * log_chunk[LOG_CHUNK_MAX];
static uint32_t log_capacity = 0;  // 確保できた件数(LOG_CHUNK_RECORDSの倍数)
static volatile bool log_enabled = false;
static volatile uint32_t log_head = 0;   // 次に書く位置
static volatile uint32_t log_total = 0;  // logStart()から記録した件数
static int log_mode = 0;
static uint32_t log_start_ms = 0;
static volatile uint32_t log_last_ms = 0;
static int log_step_prev_l = 0, log_step_prev_r = 0;  // 前の記録のときのstepperTotalGet()

static inline t_log_record & logAt(uint32_t i)
{
  return log_chunk[i / LOG_CHUNK_RECORDS][i % LOG_CHUNK_RECORDS];
}
static uint32_t logCount(void)
{
  const uint32_t total = log_total;
  return min(total, log_capacity);
}
// いちばん古い記録の位置
static uint32_t logFirst(void) { return (log_total > log_capacity) ? log_head : 0; }

static int16_t clampI16(double v)
{
  if (v > 32767.0) return 32767;
  if (v < -32768.0) return -32768;
  return (int16_t)lround(v);
}

// 空きヒープの表示。largestは1回のmalloc()で確保できる最大の大きさ、minは起動からの空きの最小
static void logHeapPrint(const char * prefix)
{
  Serial.printf(
    "%sheap free=%lu min=%lu largest=%lu log_capacity=%lu\r\n", prefix,
    (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap(),
    (unsigned long)ESP.getMaxAllocHeap(), (unsigned long)log_capacity);
}

void logInit(void)
{
  const size_t bytes = sizeof(t_log_record) * LOG_CHUNK_RECORDS;
  log_capacity = 0;
  for (int k = 0; k < LOG_CHUNK_MAX; k++) {
    if (ESP.getFreeHeap() < bytes + LOG_HEAP_KEEP) break;
    log_chunk[k] = (t_log_record *)malloc(bytes);
    if (log_chunk[k] == nullptr) break;
    log_capacity += LOG_CHUNK_RECORDS;
  }
  if (log_capacity == 0) Serial.println("log: no memory (logging disabled)");
  logHeapPrint("log: ");
}

void logStart(int mode)
{
  if (log_capacity == 0) return;
  log_enabled = false;
  log_head = 0;
  log_total = 0;
  log_mode = mode;
  log_start_ms = millis();
  log_last_ms = log_start_ms - LOG_PERIOD_MS;
  stepperTotalGet(&log_step_prev_l, &log_step_prev_r);
  log_enabled = true;
}

void logSample(
  double speed, double speed_l, double speed_r, bool wall_ctrl, bool turn, double wall_err,
  double turn_f)
{
  if (!log_enabled) return;
  int sign_l, sign_r;
  if (!stepperMoving(&sign_l, &sign_r)) return;
  const uint32_t now = millis();
  if ((now - log_last_ms) < LOG_PERIOD_MS) return;
  log_last_ms = now;

  int step_l, step_r;
  stepperTotalGet(&step_l, &step_r);
  t_log_record & r = logAt(log_head);
  r.t = (uint16_t)((now - log_start_ms) / LOG_PERIOD_MS);
  r.speed = (int16_t)speed;
  r.speed_l = (int16_t)(speed_l * sign_l);
  r.speed_r = (int16_t)(speed_r * sign_r);
  r.sen_f = (uint16_t)g_sensor.sen_f.value;
  r.sen_r = (uint16_t)g_sensor.sen_r.value;
  r.sen_l = (uint16_t)g_sensor.sen_l.value;
  r.pos = (uint8_t)((g_map.mypos.x & 0x0F) | ((g_map.mypos.y & 0x0F) << 4));
  r.flags =
    (uint8_t)(((int)g_map.mypos.dir & LOG_FLAG_DIR_MASK) | (wall_ctrl ? LOG_FLAG_WALL_CTRL : 0) |
              (turn ? LOG_FLAG_TURN : 0) | (g_sensor.sen_r.is_control ? LOG_FLAG_CTRL_R : 0) |
              (g_sensor.sen_l.is_control ? LOG_FLAG_CTRL_L : 0) |
              (g_sensor.sen_r.is_dip ? LOG_FLAG_DIP_R : 0) |
              (g_sensor.sen_l.is_dip ? LOG_FLAG_DIP_L : 0));
  r.step_l = clampI16(step_l - log_step_prev_l);
  r.step_r = clampI16(step_r - log_step_prev_r);
  log_step_prev_l = step_l;
  log_step_prev_r = step_r;
  r.wall_err = wall_ctrl ? clampI16(wall_err) : 0;
  r.turn_f = turn ? (uint8_t)constrain(lround(turn_f * 255.0), 0L, 255L) : 0;
  r.batt = (uint8_t)constrain((g_sensor.battery_value + 50) / 100, 0, 255);

  log_head = (log_head + 1) % log_capacity;
  log_total = log_total + 1;
}

// 記録を古い順に/log.binへ書く。塊の境目と輪の終わりで分けて書く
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
    size_t done = file.write((const uint8_t *)&h, sizeof(h));
    uint32_t j = 0;
    while (j < count) {
      const uint32_t p = (first + j) % log_capacity;
      const uint32_t n = min(count - j, LOG_CHUNK_RECORDS - p % LOG_CHUNK_RECORDS);
      done += file.write((const uint8_t *)&logAt(p), n * sizeof(t_log_record));
      j += n;
    }
    file.close();
    if (done != sizeof(h) + count * sizeof(t_log_record)) Serial.println("log: write failed");
  }

  controlInterruptStart();
  sensorInterruptStart();
}

// /log.binを読み、走行直後と同じ状態にする。読めなければ記録なしのまま。
// ファイルの件数が今確保できた件数より多ければ、新しい方から確保できた分だけ読む
static void logRead(void)
{
  t_log_header h;

  controlInterruptStop();
  sensorInterruptStop();
  delay(10);

  File file = SPIFFS.open(LOG_FILE, FILE_READ);
  if (file && !file.isDirectory()) {
    // 記録の形や間隔(LOG_PERIOD_MS)が今のビルドと違うファイルは読まない
    bool ok = (file.read((uint8_t *)&h, sizeof(h)) == sizeof(h)) && (h.magic == LOG_MAGIC) &&
              (h.record_size == sizeof(t_log_record)) && (h.period_ms == LOG_PERIOD_MS);
    if (ok) {
      const uint32_t count = min(h.count, log_capacity);
      ok = file.seek(sizeof(h) + (h.count - count) * sizeof(t_log_record));
      for (uint32_t j = 0; ok && (j < count); j += LOG_CHUNK_RECORDS) {
        const uint32_t n = min(count - j, (uint32_t)LOG_CHUNK_RECORDS);
        ok = file.read((uint8_t *)&logAt(j), n * sizeof(t_log_record)) == n * sizeof(t_log_record);
      }
      if (ok) {
        // ファイルには古い順に並んでいる
        log_mode = h.mode;
        log_total = count;
        log_head = count % log_capacity;
      }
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
// その前の「# heap」の行は空きヒープ(確認用)。出力の途中でスイッチを押すと打ち切る
void logPrint(void)
{
  logHeapPrint("# ");
  if (log_capacity == 0) {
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

  // modeは走行モードの番号。調整モードはLOG_MODE_ADJUSTを足した値。pulse_mmは1パルスで進む距離[mm]
  Serial.printf(
    "# log begin mode=%d period_ms=%d records=%lu capacity=%lu pulse_mm=%.6f\r\n", log_mode,
    LOG_PERIOD_MS, (unsigned long)count, (unsigned long)log_capacity, g_run.pulse);
  Serial.println(
    "t_ms,speed,speed_l,speed_r,sen_f,sen_r,sen_l,x,y,dir,wall_ctrl,turn,ctrl_r,ctrl_l,dip_r,dip_l,"
    "step_l,step_r,wall_err,turn_f,batt_mv");

  uint32_t t_high = 0;  // tが0へ戻った回数×65536
  uint16_t t_prev = 0;
  long step_l = 0, step_r = 0;  // 最初の記録からのパルス数の合計
  bool aborted = false;
  for (uint32_t i = 0; i < count; i++) {
    const t_log_record & r = logAt((first + i) % log_capacity);
    if (r.t < t_prev) t_high += 0x10000UL;
    t_prev = r.t;
    step_l += r.step_l;
    step_r += r.step_r;
    Serial.printf(
      "%lu,%d,%d,%d,%u,%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%.3f,%u\r\n",
      (unsigned long)((t_high + r.t) * LOG_PERIOD_MS), r.speed, r.speed_l, r.speed_r, r.sen_f,
      r.sen_r, r.sen_l, r.pos & 0x0F, r.pos >> 4, r.flags & LOG_FLAG_DIR_MASK,
      (r.flags & LOG_FLAG_WALL_CTRL) ? 1 : 0, (r.flags & LOG_FLAG_TURN) ? 1 : 0,
      (r.flags & LOG_FLAG_CTRL_R) ? 1 : 0, (r.flags & LOG_FLAG_CTRL_L) ? 1 : 0,
      (r.flags & LOG_FLAG_DIP_R) ? 1 : 0, (r.flags & LOG_FLAG_DIP_L) ? 1 : 0, step_l, step_r,
      r.wall_err, r.turn_f / 255.0, (unsigned)r.batt * 100);
    if (((i & 0x3F) == 0) && switchPressed()) {
      aborted = true;
      break;
    }
  }
  Serial.println(aborted ? "# log aborted" : "# log end");
  if (aborted) switchGet();  // スイッチが離されるのを待つ
}
