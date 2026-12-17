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

typedef enum { PARAM_SHORT, PARAM_FLOAT, PARAM_DOUBLE } t_param_type;

// /parameters.txtの1行(キーと値)。値がmin〜maxの外ならinitへ戻す(min>maxなら範囲チェックなし)。
// 範囲チェックの理由は設計メモ §12
typedef struct
{
  const char * key;
  t_param_type type;
  void * ptr;
  float init;
  float min;
  float max;
} t_param_entry;

#define NO_CHECK 1.0f, 0.0f
#define SPEED_RANGE MIN_SPEED, SPEED_SANITY_MAX
#define ACCEL_RANGE 0.001f, ACCEL_SANITY_MAX

// セットidのスラロームの9項目。キーはslalom_*に接尾辞sfxを付け、初期値はSLALOM_*<M>_INIT。
// 1項目を2行に並べた形を保つため、clang-formatで整形しない
// clang-format off
#define RUN_SET_SLALOM_PARAMS(sfx, id, M)                                                    \
  {"slalom_speed" sfx, PARAM_SHORT, &g_run.run_set[id].slalom_speed, SLALOM_SPEED##M##_INIT, \
   SPEED_RANGE},                                                                             \
  {"slalom_inner_ratio" sfx, PARAM_FLOAT, &g_run.run_set[id].slalom_inner_ratio,             \
   SLALOM_INNER_RATIO##M##_INIT, 0.0f, SLALOM_INNER_RATIO_MAX},                              \
  {"slalom_outer_gain" sfx, PARAM_FLOAT, &g_run.run_set[id].slalom_outer_gain,               \
   SLALOM_OUTER_GAIN##M##_INIT, 0.0f, SLALOM_OUTER_GAIN_MAX},                                \
  {"slalom_ramp_len" sfx, PARAM_FLOAT, &g_run.run_set[id].slalom_ramp_len,                   \
   SLALOM_RAMP_LEN##M##_INIT, 1.0f, SLALOM_RAMP_LEN_MAX},                                    \
  {"slalom_tread_w" sfx, PARAM_FLOAT, &g_run.run_set[id].slalom_tread_width,                 \
   SLALOM_TREAD_WIDTH##M##_INIT, 0.0f, SLALOM_TREAD_WIDTH_MAX},                              \
  {"slalom_entry_extra" sfx, PARAM_SHORT, &g_run.run_set[id].slalom_entry_extra,             \
   SLALOM_ENTRY_EXTRA##M##_INIT, SLALOM_ENTRY_EXTRA_MIN, SLALOM_ENTRY_EXTRA_MAX},            \
  {"slalom_exit_extra" sfx, PARAM_SHORT, &g_run.run_set[id].slalom_exit_extra,               \
   SLALOM_EXIT_EXTRA##M##_INIT, SLALOM_EXIT_EXTRA_MIN, SLALOM_EXIT_EXTRA_MAX},               \
  {"slalom_settle_len" sfx, PARAM_SHORT, &g_run.run_set[id].slalom_settle_len,               \
   SLALOM_SETTLE_LEN##M##_INIT, 0, SLALOM_SETTLE_LEN_MAX},                                    \
  {"slalom_front_th" sfx, PARAM_SHORT, &g_run.run_set[id].slalom_front_th,                   \
   SLALOM_FRONT_TH##M##_INIT, 0, SLALOM_FRONT_TH_MAX}
// clang-format on

static const t_param_entry param_table[] = {
  {"ref_sen_r", PARAM_SHORT, &g_sensor.base.ref_r, REF_SEN_R_INIT, NO_CHECK},
  {"ref_sen_l", PARAM_SHORT, &g_sensor.base.ref_l, REF_SEN_L_INIT, NO_CHECK},
  {"th_sen_r", PARAM_SHORT, &g_sensor.base.th_r, TH_SEN_R_INIT, NO_CHECK},
  {"th_sen_l", PARAM_SHORT, &g_sensor.base.th_l, TH_SEN_L_INIT, NO_CHECK},
  {"th_sen_f", PARAM_SHORT, &g_sensor.base.th_f, TH_SEN_F_INIT, NO_CHECK},
  {"sen_f_wall", PARAM_SHORT, &g_sensor.base.f_wall, SEN_F_WALL_INIT, NO_CHECK},
  {"sen_f_nowall", PARAM_SHORT, &g_sensor.base.f_nowall, SEN_F_NOWALL_INIT, NO_CHECK},
  {"th_sen_f_approach", PARAM_SHORT, &g_sensor.base.th_approach, TH_SEN_F_APPROACH_INIT, NO_CHECK},
  {"th_sen_f_approach_slalom", PARAM_SHORT, &g_sensor.base.th_approach_slalom,
   TH_SEN_F_APPROACH_SLALOM_INIT, NO_CHECK},
  {"th_sen_r_slalom", PARAM_SHORT, &g_sensor.base.th_r_slalom, TH_SEN_R_INIT, NO_CHECK},
  {"th_sen_l_slalom", PARAM_SHORT, &g_sensor.base.th_l_slalom, TH_SEN_L_INIT, NO_CHECK},
  {"sen_ratio", PARAM_SHORT, &g_sensor.ratio_pct, SEN_RATIO_INIT, SEN_RATIO_MIN, SEN_RATIO_MAX},
  {"maze_x", PARAM_SHORT, &g_map.maze_x, MAZESIZE_X_INIT, NO_CHECK},
  {"maze_y", PARAM_SHORT, &g_map.maze_y, MAZESIZE_Y_INIT, NO_CHECK},
  {"goal_x", PARAM_SHORT, &g_map.goal_mx, GOAL_X_INIT, NO_CHECK},
  {"goal_y", PARAM_SHORT, &g_map.goal_my, GOAL_Y_INIT, NO_CHECK},
  {"goal_x2", PARAM_SHORT, &g_map.goal_mx2, GOAL_X2_INIT, NO_CHECK},
  {"goal_y2", PARAM_SHORT, &g_map.goal_my2, GOAL_Y2_INIT, NO_CHECK},
  {"tire_d", PARAM_FLOAT, &g_run.tire_diameter, TIRE_DIAMETER_INIT, TIRE_DIAMETER_SANITY_MIN,
   TIRE_DIAMETER_SANITY_MAX},
  {"tread_w", PARAM_FLOAT, &g_run.tread_width, TREAD_WIDTH_INIT, TREAD_WIDTH_SANITY_MIN,
   TREAD_WIDTH_SANITY_MAX},
  {"con_kp", PARAM_DOUBLE, &g_run.con_wall.kp, CON_WALL_KP_INIT, NO_CHECK},
  {"con_kd", PARAM_DOUBLE, &g_run.con_wall.kd, CON_WALL_KD_INIT, NO_CHECK},
  {"turn_accel", PARAM_FLOAT, &g_run.turn_accel, TURN_ACCEL_INIT, ACCEL_RANGE},
  // 走行パラメータのセット(設計メモ §12)。最短・最速のキーは探索のキーに_fast・_fasterを付ける。
  // 速度と直進区間の加速度だけは別の名前(max_speed・max_speed_faster・fast_accel・fast_accel_faster)
  {"search_speed", PARAM_SHORT, &g_run.run_set[RUN_SET_SEARCH].speed, SEARCH_SPEED_INIT,
   SPEED_RANGE},
  {"search_accel", PARAM_FLOAT, &g_run.run_set[RUN_SET_SEARCH].accel, SEARCH_ACCEL_INIT,
   ACCEL_RANGE},
  RUN_SET_SLALOM_PARAMS("", RUN_SET_SEARCH, ),
  {"max_speed", PARAM_SHORT, &g_run.run_set[RUN_SET_FAST].speed, MAX_SPEED_INIT, SPEED_RANGE},
  {"search_accel_fast", PARAM_FLOAT, &g_run.run_set[RUN_SET_FAST].accel, SEARCH_ACCEL_FAST_INIT,
   ACCEL_RANGE},
  {"fast_accel", PARAM_FLOAT, &g_run.run_set[RUN_SET_FAST].straight_accel, FAST_ACCEL_INIT,
   ACCEL_RANGE},
  RUN_SET_SLALOM_PARAMS("_fast", RUN_SET_FAST, _FAST),
  {"max_speed_faster", PARAM_SHORT, &g_run.run_set[RUN_SET_FASTER].speed, MAX_SPEED_FASTER_INIT,
   SPEED_RANGE},
  {"search_accel_faster", PARAM_FLOAT, &g_run.run_set[RUN_SET_FASTER].accel,
   SEARCH_ACCEL_FASTER_INIT, ACCEL_RANGE},
  {"fast_accel_faster", PARAM_FLOAT, &g_run.run_set[RUN_SET_FASTER].straight_accel,
   FAST_ACCEL_FASTER_INIT, ACCEL_RANGE},
  RUN_SET_SLALOM_PARAMS("_faster", RUN_SET_FASTER, _FASTER),
  {"adjust_set", PARAM_SHORT, &g_run.adjust_set, ADJUST_SET_INIT, RUN_SET_SEARCH, RUN_SET_NUM - 1},
  {"uturn_back_len", PARAM_SHORT, &g_run.uturn_back_len, UTURN_BACK_LEN_INIT, 1, SECTION},
  {"wall_return_len", PARAM_SHORT, &g_run.wall_return_len, WALL_RETURN_LEN_INIT, 1, SECTION},
  {"uturn_speed", PARAM_SHORT, &g_run.uturn_speed, UTURN_SPEED_INIT, SPEED_RANGE},
  {"edge_pos_r", PARAM_SHORT, &g_run.edge_pos_r, EDGE_POS_R_INIT, 0, SECTION - 1},
  {"edge_pos_l", PARAM_SHORT, &g_run.edge_pos_l, EDGE_POS_L_INIT, 0, SECTION - 1},
  {"accel_wall_hold", PARAM_SHORT, &g_run.accel_wall_hold, ACCEL_WALL_HOLD_INIT, 0, HALF_SECTION},
  {"stop_wait_ms", PARAM_SHORT, &g_run.stop_wait_ms, STOP_WAIT_MS_INIT, 0, 1000},
  {"front_stop_th", PARAM_SHORT, &g_run.front_stop_th, FRONT_STOP_TH_INIT, 0, 4095},
  {"front_stop_remain", PARAM_SHORT, &g_run.front_stop_remain, FRONT_STOP_REMAIN_INIT, 1,
   HALF_SECTION},
};
static const int PARAM_COUNT = sizeof(param_table) / sizeof(param_table[0]);

static void paramStore(const t_param_entry & e, float v)
{
  switch (e.type) {
    case PARAM_SHORT:
      *(short *)e.ptr = (short)lroundf(v);
      break;
    case PARAM_FLOAT:
      *(float *)e.ptr = v;
      break;
    case PARAM_DOUBLE:
      *(double *)e.ptr = (double)v;
      break;
  }
}

static String paramFormat(const t_param_entry & e)
{
  switch (e.type) {
    case PARAM_SHORT:
      return String(*(short *)e.ptr);
    case PARAM_FLOAT:
      return String(*(float *)e.ptr, 3);
    case PARAM_DOUBLE:
      return String(*(double *)e.ptr, 3);
  }
  return "";
}

// paramSet()で値を設定したキー。paramRead()でファイルに無かったキーを見分ける
static bool param_loaded[PARAM_COUNT];

// 全パラメータを初期値にする
static void paramDefault(void)
{
  for (int i = 0; i < PARAM_COUNT; i++) {
    paramStore(param_table[i], param_table[i].init);
    param_loaded[i] = false;
  }
}

static int paramIndex(const String & key)
{
  for (int i = 0; i < PARAM_COUNT; i++) {
    if (key.equals(param_table[i].key)) return i;
  }
  return -1;
}

// セットに分ける前の古い/parameters.txtには、最短・最速の追加のキーが無い。そのキーには、分ける前に
// 共通だった値(探索のセットのキー。最速の直進区間の加速度はfast_accel)を写す(設計メモ §12)
static void paramFallbackRunSet(void)
{
  static const char * const base[] = {
    "search_accel",    "slalom_speed",   "slalom_inner_ratio", "slalom_outer_gain",
    "slalom_ramp_len", "slalom_tread_w", "slalom_entry_extra", "slalom_exit_extra",
  };
  auto copyIfMissing = [](const String & key, const String & from) {
    const int dst = paramIndex(key), src = paramIndex(from);
    // 写すのは、写し元がファイルにあって写し先が無いときだけ(どちらも無ければ初期値のまま)
    if ((dst < 0) || (src < 0) || param_loaded[dst] || !param_loaded[src]) return;
    const t_param_entry & d = param_table[dst];
    const t_param_entry & s = param_table[src];
    if (d.type != s.type) return;
    switch (d.type) {
      case PARAM_SHORT:
        *(short *)d.ptr = *(short *)s.ptr;
        break;
      case PARAM_FLOAT:
        *(float *)d.ptr = *(float *)s.ptr;
        break;
      case PARAM_DOUBLE:
        *(double *)d.ptr = *(double *)s.ptr;
        break;
    }
  };
  for (const char * b : base) {
    copyIfMissing(String(b) + "_fast", b);
    copyIfMissing(String(b) + "_faster", b);
  }
  copyIfMissing("fast_accel_faster", "fast_accel");
}

int paramCount(void) { return PARAM_COUNT; }

const char * paramKey(int index) { return param_table[index].key; }

// キーに対応するパラメータへ値を設定する。範囲外なら初期値に戻す。未知のキーはfalse
bool paramSet(const String & key, const String & value)
{
  for (int i = 0; i < PARAM_COUNT; i++) {
    const t_param_entry & e = param_table[i];
    if (!key.equals(e.key)) continue;
    float v = value.toFloat();
    if ((e.min <= e.max) && ((v < e.min) || (v > e.max))) {
      Serial.printf("parameter %s invalid (%f) -> fallback to init\r\n", e.key, v);
      v = e.init;
    }
    paramStore(e, v);
    param_loaded[i] = true;
    return true;
  }
  return false;
}

// パラメータから決まる値(1パルスの距離・センサの判定値・スラロームの張り出し)を作り直す。
// 3つのセットの張り出しを計算して表示し、最後に探索のセットを選んでおく(設計メモ §12)
void paramApply(void)
{
  g_run.pulse = g_run.tire_diameter * PI / PULSE_PER_REV;
  g_sensor.applyRatio();
  g_run.runSetSelect(RUN_SET_FASTER, true);
  g_run.runSetSelect(RUN_SET_FAST, true);
  g_run.runSetSelect(RUN_SET_SEARCH, true);
}

// paramSet()で値を変えた後に呼ぶ。迷路の大きさとゴールを検証し、大きさが変わっていたら迷路情報を
// 消す。パラメータから決まる値を作り直してFlashへ保存する(Web/シリアル共通)
void paramCommit(short old_maze_x, short old_maze_y)
{
  // 迷路の大きさが変わると外周の壁も変わるため、迷路情報を消去する(設計メモ §9)
  g_map.mazeSizeValidate();
  if ((g_map.maze_x != old_maze_x) || (g_map.maze_y != old_maze_y)) {
    mapErase();
  }
  g_map.goalValidate();
  paramApply();
  paramWrite();
}

// パラメータの分類。0はモードで変わらない値、1〜3は走行パラメータのセット(RUN_SET_* + 1)
static int paramGroup(const t_param_entry & e)
{
  const char * p = (const char *)e.ptr;
  for (int id = 0; id < RUN_SET_NUM; id++) {
    const char * b = (const char *)&g_run.run_set[id];
    if ((p >= b) && (p < b + sizeof(t_run_set))) return id + 1;
  }
  return 0;
}

// パラメータを「key value」形式でシリアルへ出力する。groupが0〜3ならその分類だけ、負なら全部
void paramPrint(int group)
{
  for (int i = 0; i < PARAM_COUNT; i++) {
    if ((group >= 0) && (paramGroup(param_table[i]) != group)) continue;
    Serial.printf("%s %s\r\n", param_table[i].key, paramFormat(param_table[i]).c_str());
  }
}

static void paramSerialExec(String line)
{
  line.trim();
  if (line.length() == 0) return;
  int sp = line.indexOf(' ');
  String cmd = (sp < 0) ? line : line.substring(0, sp);
  String args = (sp < 0) ? "" : line.substring(sp + 1);
  args.trim();

  if (cmd.equals("list")) {
    if (args.length() == 0) {
      paramPrint();
    } else if ((args.length() == 1) && (args[0] >= '0') && (args[0] <= '0' + RUN_SET_NUM)) {
      paramPrint(args[0] - '0');
    } else {
      Serial.println("usage: list [0(common)|1(search)|2(fast)|3(faster)]");
    }
    return;
  }
  if (cmd.equals("list_r")) {
    g_misc.modeListPrint();
    return;
  }
  if (cmd.equals("list_a")) {
    g_adjust.modeListPrint();
    return;
  }
  if (cmd.equals("map")) {
    g_adjust.mapView();  // 調整モード11と同じ表示
    return;
  }
  if (cmd.equals("path")) {
    if (!g_fast.pathShow(args.toInt())) Serial.println("usage: path <4|5|8>");
    return;
  }
  if (cmd.equals("log")) {
    logPrint();  // 走行モード9と同じ出力
    return;
  }
  if (cmd.equals("set")) {
    // 「キー 値」の組を並べて書ける。ゴールや迷路の大きさは、組をすべて設定してからまとめて検証する。
    // 1組ずつ検証すると、途中の組み合わせ(スタートを含むゴールなど)で初期値に戻ってしまう
    static const int SET_PAIR_MAX = 8;
    String keys[SET_PAIR_MAX], values[SET_PAIR_MAX];
    int n = 0;
    bool ok = true;
    while (args.length() > 0) {
      const int sp_k = args.indexOf(' ');
      if ((sp_k < 0) || (n >= SET_PAIR_MAX)) {
        ok = false;
        break;
      }
      keys[n] = args.substring(0, sp_k);
      args = args.substring(sp_k + 1);
      args.trim();
      const int sp_v = args.indexOf(' ');
      values[n] = (sp_v < 0) ? args : args.substring(0, sp_v);
      args = (sp_v < 0) ? "" : args.substring(sp_v + 1);
      args.trim();
      n++;
    }
    if (!ok || (n == 0)) {
      Serial.println("usage: set <key> <value> [<key> <value> ...]");
      return;
    }
    // 知らないキーがあれば、どれも設定しない
    for (int j = 0; j < n; j++) {
      if (paramIndex(keys[j]) < 0) {
        Serial.printf("unknown key: %s\r\n", keys[j].c_str());
        return;
      }
    }
    const short old_maze_x = g_map.maze_x, old_maze_y = g_map.maze_y;
    for (int j = 0; j < n; j++) paramSet(keys[j], values[j]);
    paramCommit(old_maze_x, old_maze_y);
    for (int j = 0; j < n; j++) {
      const t_param_entry & e = param_table[paramIndex(keys[j])];
      Serial.printf("%s = %s\r\n", e.key, paramFormat(e).c_str());
    }
    buzzerEnable(INC_FREQ);
    delay(30);
    buzzerDisable();
    return;
  }
  Serial.println(
    "commands: list [group] | list_r | list_a | map | path <mode> | log | set <key> <value> ...");
}

// USBシリアルからのパラメータ設定コマンドを受け付ける(ブロックしない)
void paramSerialPoll(void)
{
  static String buf;
  while (Serial.available()) {
    char c = Serial.read();
    if ((c == '\r') || (c == '\n')) {
      paramSerialExec(buf);
      buf = "";
    } else if (buf.length() < 64) {
      buf += c;
    }
  }
}

// 全パラメータを初期値に戻し、/parameters.txtへ書き込む
void flashInit(void)
{
  Serial.println("\n\r parameter init /parameters.txt");
  paramDefault();
  paramWrite();
}

// SPIFFSを初期化し、必要ならパラメータを初期化
void flashBegin(void)
{
  controlInterruptStop();
  sensorInterruptStop();
  delay(100);

  Serial.println("begin SPIFFS");
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
    delay(100);
  }
  Serial.println("end SPIFFS");

  if (switchGet() == SW_CM) {
    delay(10);
    flashInit();
  }

  controlInterruptStart();
  sensorInterruptStart();
}

// 迷路の壁情報をバイナリ形式でSPIFFSへ保存
void mapWrite(void)
{
  String file_tmp;
  unsigned char data_temp;
  file_tmp = "/map.txt";

  controlInterruptStop();
  sensorInterruptStop();

  Serial.printf("\n\r map_data write ");
  Serial.println(file_tmp);

  File file = SPIFFS.open(file_tmp, FILE_WRITE);
  if (!file) {
    Serial.println("- failed to open file for writing");
    controlInterruptStart();  // 途中で戻るときも割り込みを再開する(設計メモ §10)
    sensorInterruptStart();
    return;
  }
  // ファイルは16x16=256バイトのまま、実際の迷路範囲(maze_x/maze_y)外は0を書く(範囲外参照の防止、設計メモ §10)
  for (int i = 0; i < 16; i++) {
    for (int j = 0; j < 16; j++) {
      if ((i >= g_map.maze_x) || (j >= g_map.maze_y)) {
        data_temp = 0;
      } else {
        data_temp = g_map.wallDataGet(i, j, north) + (g_map.wallDataGet(i, j, east) << 2) +
                    (g_map.wallDataGet(i, j, south) << 4) + (g_map.wallDataGet(i, j, west) << 6);
      }
      if (file.write(data_temp)) {
      } else {
        Serial.println("- write failed");
      }
    }
  }

  file.close();
  controlInterruptStart();
  sensorInterruptStart();
}

// 壁情報を未知の状態へ戻して/map.txtへ書き戻す(走行モード6用)。詳細は設計メモ §10参照
void mapErase(void)
{
  g_map.mapClear();
  mapWrite();
}

// SPIFFSから迷路の壁情報を読み込む
void mapCopy(void)
{
  String file_tmp;
  unsigned char read_data;

  controlInterruptStop();
  sensorInterruptStop();

  File file = SPIFFS.open("/map.txt", FILE_READ);
  if (!file || file.isDirectory()) {
    Serial.println("- failed to open file for reading");
    controlInterruptStart();  // 途中で戻るときも割り込みを再開する(設計メモ §10)
    sensorInterruptStart();
    return;
  }
  for (int i = 0; i < 16; i++) {
    for (int j = 0; j < 16; j++) {
      if (file.available()) {
        read_data = file.read();
        if ((i >= g_map.maze_x) || (j >= g_map.maze_y)) continue;  // 範囲外へ書かない(設計メモ §10)
        g_map.wallDataSet(i, j, north, read_data & 0x03);
        g_map.wallDataSet(i, j, east, (read_data >> 2) & 0x03);
        g_map.wallDataSet(i, j, south, (read_data >> 4) & 0x03);
        g_map.wallDataSet(i, j, west, (read_data >> 6) & 0x03);
      } else {
        Serial.println("Read Error");
      }
    }
  }
  file.close();
  controlInterruptStart();
  sensorInterruptStart();
}

// 現在のパラメータをファイルへ保存
void paramWrite(void)
{
  String text;
  for (int i = 0; i < PARAM_COUNT; i++) {
    text += String(param_table[i].key) + ' ' + paramFormat(param_table[i]) + '\n';
  }

  // Flashを読み書きする間は割り込みを止める
  controlInterruptStop();
  sensorInterruptStop();
  delay(10);
  writeFile(SPIFFS, "/parameters.txt", text);
  controlInterruptStart();
  sensorInterruptStart();
}

// パラメータファイルを読み込み、各モジュールへ反映
void paramRead(void)
{
  String cmds[2] = {"\0"};  // 分割された文字列を格納する配列

  // Flashを読み書きする間は割り込みを止める
  controlInterruptStop();
  sensorInterruptStop();
  delay(10);

  // ファイルに無いキーは初期値のまま使う(古いparameters.txt対策、設計メモ §12)
  paramDefault();
  // goal_x2/y2が無い古いファイルでは1区画ゴール(goal_x/yと同じ)として扱う(設計メモ §9)
  g_map.goal_mx2 = g_map.goal_my2 = -1;

  File file = SPIFFS.open("/parameters.txt");
  if (!file || file.isDirectory()) {
    Serial.println("- failed to open file for reading");
    flashInit();
  } else {
    Serial.println("- read from file:");
    while (file.available()) {
      split(file.readStringUntil('\n'), ' ', cmds, 2);
      // 削除したパラメータのキーは読み飛ばす(設計メモ §12)
      if (!paramSet(cmds[0], cmds[1])) {
        Serial.print("parameter unknown key (ignored) ");
        Serial.println(cmds[0]);
      }
      cmds[0] = "";
      cmds[1] = "";
    }
    file.close();
  }
  paramFallbackRunSet();

  if (g_map.goal_mx2 < 0) g_map.goal_mx2 = g_map.goal_mx;
  if (g_map.goal_my2 < 0) g_map.goal_my2 = g_map.goal_my;
  g_map.mazeSizeValidate();
  g_map.mapClear();  // 起動時の壁情報(外周)を読み込んだ迷路の大きさで作り直す(設計メモ §9)
  g_map.goalValidate();
  paramApply();
  controlInterruptStart();
  sensorInterruptStart();
}

// dataをdelimiterで区切り、dst[0]〜dst[dst_count-1]へ順に足す。続いた区切りは1つとみなす。
// 区切った数を返す。dst_countより多ければ、そこで止めて-1を返す
int split(String data, char delimiter, String * dst, int dst_count)
{
  int index = 0;
  int datalength = data.length();
  for (int i = 0; i < datalength; i++) {
    char tmp = data.charAt(i);
    if (tmp == delimiter) {
      if (dst[index].length() == 0) continue;
      index++;
      if (index >= dst_count) return -1;
    } else
      dst[index] += tmp;
  }
  return (index + 1);
}

void writeFile(fs::FS & fs, String path, String message)
{
  Serial.printf("Writing file: ");
  Serial.println(path);

  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("- failed to open file for writing");
    return;
  }
  if (file.print(message)) {
  } else {
    Serial.println("- frite failed");
  }
  file.close();
}

void appendFile(fs::FS & fs, String path, String message)
{
  Serial.printf("Appending to file: ");
  Serial.println(path);

  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("- failed to open file for appending");
    return;
  }
  if (file.print(message)) {
  } else {
    Serial.println("- append failed");
  }
  file.close();
}
