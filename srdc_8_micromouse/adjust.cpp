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

ADJUST g_adjust;

// スラロームの間の直進。終わりの速度はslalom_speed。最高速度と加速度は、探索のセットではsearch_speedと
// search_accel、最短・最速のセットでは最短走行と同じmax_speedとfast_accel(設計メモ §12)。
// 最高速度がslalom_speedより遅ければ、straight()がslalom_speedまで上げる。減速はslalom_settle_len手前で終える
static void slalomStraight(int len)
{
  const bool search = (g_run.adjust_set == RUN_SET_SEARCH);
  const int v_max = search ? g_run.search_speed : g_run.max_speed;
  const float acc = search ? 0.0f : g_run.fast_accel;
  g_run.straightToSlalom(len, v_max, acc);
}

// センサ値と電池電圧をシリアルモニタに表示
// いずれかのスイッチを押すと表示を終了して呼び出し元へ戻る
void ADJUST::adcView(void)
{
  motorDisable();

  while (switchGet() == 0) {
    Serial.printf("r_sen        is\t%d   \r\n", g_sensor.sen_r.value);
    Serial.printf("f_sen        is\t%d   \r\n", g_sensor.sen_f.value);
    Serial.printf("l_sen        is\t%d   \r\n", g_sensor.sen_l.value);
    Serial.printf("VDD          is\t%d mV\r\n", g_sensor.battery_value);
    // LEDを点ける直前の消灯時の値(前/右/左)。上のセンサ値はこれを引いた後の値(設計メモ §15)
    Serial.printf(
      "ambient F/R/L\t%u %u %u\r\n", g_sensor.ambient[0], g_sensor.ambient[1],
      g_sensor.ambient[2]);
    // SLED_WINDOW_MAX_USを超えて捨てた読み取りの累計(前/右/左)。WiFi接続中に増える
    Serial.printf(
      "reject F/R/L\t%lu %lu %lu\r\n", g_sensor.sample_reject[0], g_sensor.sample_reject[1],
      g_sensor.sample_reject[2]);
    // LED点灯からAD変換が終わるまでの時間[us]の最大値(前/右/左)。左3つは前回の表示から、max()は
    // 起動からの最大。0に戻す間にsensorTaskが書いた値を1つ失うことがあるが、確認用なので気にしない
    Serial.printf(
      "on_us F/R/L\t%u %u %u  max(%u %u %u)\r\n", g_sensor.sled_on_us_max[0],
      g_sensor.sled_on_us_max[1], g_sensor.sled_on_us_max[2], g_sensor.sled_on_us_max_all[0],
      g_sensor.sled_on_us_max_all[1], g_sensor.sled_on_us_max_all[2]);
    for (int i = 0; i < 3; i++) g_sensor.sled_on_us_max[i] = 0;
    Serial.printf("core timer0/sensor\t%d %d\r\n", g_core_timer0, g_core_sensor);
    Serial.printf("\n\r");
    delay(100);
    Serial.printf("\x1b[2J");
    Serial.printf("\x1b[0;0H");
  }
}

// 指定区間数を直進して走行を確認
void ADJUST::straightCheck(int section_check)
{
  motorEnable();
  delay(500);
  g_run.startAccelerate(HALF_SECTION, g_run.search_speed);
  if (section_check > 1) {
    g_run.straight(
      SECTION * (section_check - 1), g_run.search_speed, g_run.max_speed, g_run.search_speed);
  }
  g_run.decelerate(HALF_SECTION, g_run.search_speed);

  motorDisable();
}

// 回転動作を確認
void ADJUST::rotationCheck(void)
{
  motorEnable();
  delay(500);
  g_run.rotate(right, 1);
  delay(200);
  g_run.rotate(left, 1);
  delay(200);
  g_run.rotate(right, 2);
  delay(200);
  g_run.rotate(left, 2);
  delay(200);
  for (int i = 0; i < 8; i++) {
    g_run.rotate(right, 1);
  }
  motorDisable();
}

// 4x4区画コースの最外周をスラローム旋回でつないで周回する。各辺は2区画の直進+角の
// slalomCell()。スイッチの判定は角を曲がった後の区画境界でのみ行う(設計メモ §3)。
// 旋回はslalomCell(right, true)で呼び、直進中とスラローム中でLEDの表示を変える。直進はslalomStraight()
void ADJUST::circuitCheck(void)
{
  motorEnable();
  delay(500);

  g_run.startAccelerate(HALF_SECTION, g_run.slalom_speed);

  do {
    slalomStraight(SECTION * 2);
    g_run.slalomCell(right, true);
  } while (!switchPressed());

  g_run.decelerate(HALF_SECTION, g_run.speed);
  switchGet();  // 止めてから、スイッチが離されるのを待つ
  motorDisable();
}

// 連続旋回(S字)・旋回直後の再加速・U字(同方向の連続旋回)を一続きに確認する。
// スタートから 右→左→1区画直進→右→右 の順に曲がれるコースで行う(設計メモ §3)
void ADJUST::slalomSequenceCheck(void)
{
  motorEnable();
  delay(500);

  ledSet(0b0001);
  g_run.startAccelerate(HALF_SECTION, g_run.slalom_speed);

  // 連続旋回(S字): 区画境界ごとにslalomCell()をつなぐ
  ledSet(0b0010);
  g_run.slalomCell(right);
  g_run.slalomCell(left);

  // 旋回の直後に直進する
  ledSet(0b0001);
  slalomStraight(SECTION);

  // U字: 同方向のslalomCell()を2回つなぐ
  ledSet(0b0100);
  g_run.slalomCell(right);
  g_run.slalomCell(right);

  ledSet(0b0001);
  g_run.decelerate(HALF_SECTION, g_run.speed);

  motorDisable();
}

// th_approachを決めるための測定。センサでは止まらないようにして(th=INT_MAX)壁へ向けて走り、走行距離と前センサ値を
// Serialへ出力する。スイッチで即停止できる。詳細は設計メモ §4参照
void ADJUST::straightSensorDiag(float section_check)  // 最大走行区画数(壁の手前で止まる値にすること)
{
  motorEnable();
  delay(500);
  g_run.startAccelerate(HALF_SECTION, g_run.search_speed);
  if (!g_run.oneStepDynamic((int)(SECTION * section_check), g_run.search_speed, INT_MAX, true)) {
    g_run.decelerate(HALF_SECTION, g_run.speed);
  }
  motorDisable();
}

// 前壁が見えるまで直進し、区画中心で止まる(壁制御のゲイン調整用)。モード2と同じくth_approachで
// 区画境界とみなしてdecelerate(HALF_SECTION)する。走行中はログを出し、スイッチで即停止できる(STEP8_GUIDE.md §5)。
// 壁切れ補正はせず、横壁が切れた位置だけをログに出す(設計メモ §17)
void ADJUST::straightToWallCheck(void)
{
  const int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる速度

  motorEnable();
  delay(500);
  g_run.startAccelerate(HALF_SECTION, cruise_speed);
  if (!g_run.oneStepDynamic(
        SECTION * MAZESIZE_MAX, cruise_speed, g_sensor.th_approach, true)) {
    g_run.decelerate(HALF_SECTION, g_run.speed);
  }
  motorDisable();
}

// 単発のslalomCell()の確認(モード3と同じ入り方)。スタートから2区画直進した区画(前壁あり)で
// 曲がり、次の区画の中心で止まる。張り出しslalom_offsetをSerialへ出力する(設計メモ §3)。
// 直進中はLED_PHASE_STRAIGHT、スラローム中はLED_PHASE_SLALOMを点ける
void ADJUST::slalomTurnCheck(t_local_direction dir)
{
  Serial.printf("slalom_offset = %.1f mm\r\n", g_run.slalom_offset);
  motorEnable();
  delay(500);
  ledSet(LED_PHASE_STRAIGHT);
  g_run.startAccelerate(HALF_SECTION, g_run.search_speed);
  g_run.oneStepDynamic(
    SECTION * 2, g_run.search_speed, g_sensor.th_approach_slalom, false, DYNAMIC_EXTEND_LEN);
  g_run.slalomCell(dir, true);
  g_run.decelerate(HALF_SECTION, g_run.speed);
  motorDisable();
}

// 「決定」を待って前・右・左のセンサを約1秒平均し、ベース値(Sensor ratio=100%相当)で返す。「次」ならfalse
static bool sensorSample(short * f, short * r, short * l)
{
  const int samples = 100;
  unsigned char sw;
  while ((sw = switchGet()) == 0) delay(10);
  if (sw != SW_CM) return false;
  delay(500);  // スイッチを押した手がセンサにかからないよう待つ

  long sum_f = 0, sum_r = 0, sum_l = 0;
  for (int i = 0; i < samples; i++) {
    sum_f += g_sensor.sen_f.value;
    sum_r += g_sensor.sen_r.value;
    sum_l += g_sensor.sen_l.value;
    delay(10);
  }
  const long div = (long)samples * g_sensor.ratio_pct / 100;
  *f = (short)((sum_f + div / 2) / div);
  *r = (short)((sum_r + div / 2) / div);
  *l = (short)((sum_l + div / 2) / div);
  return true;
}

// 壁1枚の色。白=既知(壁あり/なし)、赤=未知、黄=それ以外(仮想壁など)
static const char * mapWallColor(char wall)
{
  if (wall == NOWALL || wall == WALL) return "\x1b[37m";
  if (wall == _UNKNOWN) return "\x1b[31m";
  return "\x1b[33m";
}

// 迷路の横の壁1列(各区画のdir側)を「+--+」の形で出力する
static void mapViewHorizontal(int y, t_global_direction dir)
{
  Serial.printf("+");
  for (int x = 0; x < g_map.maze_x; x++) {
    const char w = g_map.wallDataGet(x, y, dir);
    Serial.printf("%s%s\x1b[37m+", mapWallColor(w), (w == NOWALL) ? "  " : "--");
  }
  Serial.printf("\r\n");
}

// Flashに保存した迷路の壁情報を読み込み、シリアルモニタに表示する。
// 表示のためにg_mapの壁情報を保存した内容で上書きする
void ADJUST::mapView(void)
{
  mapCopy();
  mapDraw();
}

// g_mapの壁情報をシリアルモニタに表示する。上が北、左下がスタート。色はmapWallColor()を参照。
// cellがnullptrでなければ、各区画の中にcell(x,y)が返す2文字(色の制御文字を含んでよい)を出す
void ADJUST::mapDraw(const char * (*cell)(int x, int y))
{
  Serial.printf("\x1b[2J\x1b[0;0H");
  Serial.printf("maze %dx%d  goal (%d,%d)", g_map.maze_x, g_map.maze_y, g_map.goal_mx, g_map.goal_my);
  if (g_map.goal_mx2 >= 0) Serial.printf("-(%d,%d)", g_map.goal_mx2, g_map.goal_my2);
  Serial.printf("\r\n");

  mapViewHorizontal(g_map.maze_y - 1, north);
  for (int y = g_map.maze_y - 1; y >= 0; y--) {
    const char w_west = g_map.wallDataGet(0, y, west);
    Serial.printf("%s%c", mapWallColor(w_west), (w_west == NOWALL) ? ' ' : '|');
    for (int x = 0; x < g_map.maze_x; x++) {
      const char w = g_map.wallDataGet(x, y, east);
      const char * text = (cell != nullptr) ? cell(x, y) : nullptr;
      Serial.printf(
        "%s%s%c", (text != nullptr) ? text : "  ", mapWallColor(w), (w == NOWALL) ? ' ' : '|');
    }
    Serial.printf("\x1b[37m\r\n");
    mapViewHorizontal(y, south);
  }
  Serial.printf("\x1b[0m");
}

// センサの基準値としきい値をまとめて測って保存する(設計メモ §7)。どの手順も機体の中心を区画境界に合わせて置く。
// 区画境界では横センサの光が次の区画の横壁の中ほどに当たるので、柱を読まない。前センサの壁の判定も区画境界で行う。
// 手順ごとにLEDで番号(1〜4)を出し、「決定」で測る。「次」でその手順を飛ばし、前の値のままにする
//   1. 左右の中央。次の区画の左右の壁と奥の壁(174mm先)あり → 横センサの基準値、前センサの壁ありの値
//   2. 次の区画の3枚の壁を外す(その先の壁は残す) → 前・横センサの壁なしの値
//   3. 横の壁を戻し、左の壁に寄せる → 右センサが遠い壁を見たときの値
//   4. 右の壁に寄せる → 左センサが遠い壁を見たときの値
// しきい値は、前センサは壁あり(1)となし(2)の相乗平均、横センサは遠い壁(3・4)と壁なし(2)の平均にする。
// 到達しきい値、front_stop_th、セットごとのslalom_front_thは、前センサの壁ありの値に比率を掛けて決める。
// 測った値から決まるものだけを書き換えて保存する
void ADJUST::sensorCalib(void)
{
  t_sensor_base & b = g_sensor.base;
  short f, r, l;
  short r_nowall = 0, l_nowall = 0, r_far = 0, l_far = 0;
  bool got_wall = false, got_nowall = false, got_far_r = false, got_far_l = false;

  Serial.println("[1/4] center on cell boundary, centered left-right, walls left/right/far side of next cell");
  Serial.println("      -> SW (next: skip)");
  ledSet(0b0001);
  if (sensorSample(&f, &r, &l)) {
    b.ref_r = r;
    b.ref_l = l;
    b.f_wall = f;
    got_wall = true;
    Serial.printf("      ref_sen_r=%d ref_sen_l=%d sen_f_wall=%d\r\n", r, l, f);
    g_misc.buttonOk();
  }

  Serial.println("[2/4] remove the 3 walls of the next cell (keep the walls beyond) -> SW (next: skip)");
  ledSet(0b0010);
  if (sensorSample(&f, &r, &l)) {
    b.f_nowall = f;
    r_nowall = r;
    l_nowall = l;
    got_nowall = true;
    Serial.printf("      sen_f_nowall=%d r=%d l=%d\r\n", f, r, l);
    g_misc.buttonOk();
  }

  Serial.println("[3/4] put the side walls back, push the body against the LEFT wall -> SW (next: skip)");
  ledSet(0b0100);
  if (sensorSample(&f, &r, &l)) {
    r_far = r;
    got_far_r = true;
    Serial.printf("      r=%d\r\n", r);
    g_misc.buttonOk();
  }

  Serial.println("[4/4] push the body against the RIGHT wall -> SW (next: skip)");
  ledSet(0b1000);
  if (sensorSample(&f, &r, &l)) {
    l_far = l;
    got_far_l = true;
    Serial.printf("      l=%d\r\n", l);
  }

  if (!got_wall && !got_nowall && !got_far_r && !got_far_l) {
    Serial.println("nothing measured");
    return;
  }
  // 前センサは、片方だけ測ったときも保存済みのもう片方と組み合わせる。値は距離のおよそ2乗に反比例するので、
  // 相乗平均にして、壁ありの側の遅れと壁なしの側の進みすぎに同じくらいの余裕を持たせる(設計メモ §7)。
  // 壁なしの値が0に近いとしきい値が下がりすぎるので、壁ありの値の1/16を下限にする
  if (got_wall || got_nowall) {
    const float nowall = max((float)b.f_nowall, (float)b.f_wall / 16.0f);
    b.th_f = (short)lroundf(sqrtf((float)b.f_wall * nowall));
  }
  // 前センサのしきい値は、前壁ありの値に、実機で合わせた値から決めた比率を掛けて作る(設計メモ §7)。
  // front_stop_thとslalom_front_thは、0(使わない)にしてあれば0のままにする
  auto permil = [&](int pml) { return (short)(((long)b.f_wall * pml + 500) / 1000); };
  if (got_wall) {
    b.th_approach = permil(FRONT_APPROACH_PML);
    b.th_approach_slalom = permil(FRONT_APPROACH_SLALOM_PML);
    if (g_run.front_stop_th > 0) g_run.front_stop_th = permil(FRONT_STOP_TH_PML);
    static const int front_pml[RUN_SET_NUM] = {
      SLALOM_FRONT_TH_PML, SLALOM_FRONT_TH_FAST_PML, SLALOM_FRONT_TH_FASTER_PML};
    for (int id = 0; id < RUN_SET_NUM; id++) {
      short & th = g_run.run_set[id].slalom_front_th;
      if (th > 0) th = permil(front_pml[id]);
    }
  }
  // 横センサの壁なしの値は保存しないので、しきい値は手順2と3(4)を両方測ったときだけ作る。
  // モード3の側壁しきい値も同じ値にする(設計メモ §5)
  if (got_nowall && got_far_r) b.th_r = b.th_r_slalom = (r_far + r_nowall) / 2;
  if (got_nowall && got_far_l) b.th_l = b.th_l_slalom = (l_far + l_nowall) / 2;
  paramApply();
  paramWrite();
  Serial.printf(
    "ref_sen_r=%d ref_sen_l=%d th_sen_r=%d th_sen_l=%d (th_sen_r/l_slalom too)\r\n", b.ref_r,
    b.ref_l, b.th_r, b.th_l);
  Serial.printf(
    "th_sen_f=%d th_sen_f_approach=%d th_sen_f_approach_slalom=%d (base)\r\n", b.th_f,
    b.th_approach, b.th_approach_slalom);
  Serial.printf(
    "front_stop_th=%d slalom_front_th=%d/%d/%d (search/fast/faster, base)\r\n", g_run.front_stop_th,
    g_run.run_set[RUN_SET_SEARCH].slalom_front_th, g_run.run_set[RUN_SET_FAST].slalom_front_th,
    g_run.run_set[RUN_SET_FASTER].slalom_front_th);
  g_misc.buttonOk();
}
// 「決定」(SW2)がこの時間以上押され続けたら、調整メニューから走行モードの選択へ戻る
static const uint32_t MENU_EXIT_HOLD_MS = 1000;

// 「決定」が押されていれば離されるまで待ち、長押しならtrueを返す。長押しになった時点で
// 確認音を鳴らし、離してよいことを知らせる。押されていなければすぐfalseを返す
static bool menuExitHeld(void)
{
  if (digitalRead(SW2) != LOW) return false;
  const uint32_t t0 = millis();
  bool held = false;
  while (digitalRead(SW2) == LOW) {
    if (!held && millis() - t0 >= MENU_EXIT_HOLD_MS) {
      held = true;
      buzzerEnable(DEC_FREQ);
      delay(80);
      buzzerEnable(INC_FREQ);
      delay(80);
      buzzerEnable(DEC_FREQ);
      delay(80);
      buzzerDisable();
    }
    delay(20);
  }
  return held;
}

// 調整メニュー。番号をLEDに表示し(7以下はLED3点滅、8以上は4ビット)、「次」で番号を選び、「決定」でmodeExec()を実行する。
// 「決定」の長押し、またはmodeExec()が1を返したら(ADJUST_MODE_EXITを選んだら)走行モードの選択へ戻る
void ADJUST::menu(void)
{
  unsigned char l_mode = 1;
  char LED3_data = 0;
  char sw;

  while (1) {
    ledSet(l_mode);
    while (1) {
      if (digitalRead(SW2) == LOW) {
        // 「決定」は離すまで待って長押しかを判定する。短押しなら通常の「決定」として扱う
        if (menuExitHeld()) return;
        sw = SW_CM;
        break;
      }
      sw = switchGet();
      if (sw != 0) break;
      paramSerialPoll();  // 待機中はUSBシリアルからのパラメータ設定を受け付ける
      delay(33);
      LED3_data ^= 1;
      if (l_mode < 8) {
        ledSet((l_mode & 0x7) + ((LED3_data << 3) & 0x08));  // 7以下は下位3ビット+LED3点滅
      } else {
        // 8以上はLED3も番号に使うので点滅させず4ビットで表示する。走行モード(1〜7)では
        // LED3が点かないので、LED3の点灯で調整メニューと区別できる
        ledSet(l_mode & 0xF);
      }
    }
    LED3_data = 0;
    switch (sw) {
      case SW_RM:
        l_mode = g_misc.buttonInc(l_mode, ADJUST_MODE_EXIT, 1);
        break;
      case SW_CM: {
        g_misc.buttonOk();
        g_mode_running = true;
        logStart(LOG_MODE_ADJUST + l_mode);  // 走る調整モードの走行ログを残す(設計メモ §16)
        const unsigned char ret = modeExec(l_mode);
        motorDisable();
        logStop();
        g_mode_running = false;
        if (ret == 1) {
          return;
        }
        break;
      }
      default:
        break;
    }
  }
}

// 調整モードの一覧をシリアルへ出力する(USBシリアルのlist_a)。modeExec()のcaseと対応させること
void ADJUST::modeListPrint(void)
{
  static const char * const names[] = {
#if USE_WEB
    "1: web server (192.168.4.1)",
#else
    "1: web server (disabled: USE_WEB 0)",
#endif
    "2: rotation check (tread_w)",
    "3: circuit check (4x4 slalom lap)",
    "4: straight to front wall (con_kp, edge_pos)",
    "5: straight 7 sections (tire_d)",
    "6: adc view (serial)",
    "7: slalom sequence check",
    "8: straight sensor diag",
    "9: slalom turn check (right)",
    "10: sensor calib (side ref/threshold, front threshold/approach)",
    "11: map view (serial)",
  };
  for (const char * n : names) Serial.println(n);
  Serial.printf("%d: exit to main menu\r\n", ADJUST_MODE_EXIT);
}

// 選択された調整項目を実行
unsigned char ADJUST::modeExec(unsigned char l_mode)
{
  motorDisable();
  // 調整モードはadjust_setで選んだセットの値で走る(設計メモ §12)
  g_run.runSetSelect((t_run_set_id)g_run.adjust_set);
  switch (l_mode) {
    case 1:
#if USE_WEB
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      delay(500);
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      webServerSetup(); // センサ値の確認とパラメータ調整用のWebサーバを起動する(192.168.4.1)
      // Webでセンサの値のばらつきが大きく判断できない時は、調整モード6(adcView)でシリアルモニタから確認
#else
      // Webをビルドに入れていない(parameter.hのUSE_WEB)
      Serial.println("web disabled (USE_WEB 0)");
      buzzerEnable(DEC_FREQ);
      delay(300);
      buzzerDisable();
#endif
      break;
    case 2:
      rotationCheck();  // トレッド幅の調整用。旋回角度が足りなければ大きくする
      break;
    case 3:
      circuitCheck();    // 4x4コース最外周をスラローム周回で確認
      break;
    case 4:
      // 壁制御のゲインの調整用。壁際に置き、3〜4区画で中央に寄るよう合わせる。
      // 横壁が途中で切れるように置くと、壁切れの位置(edge_pos_r/l)も測れる(設計メモ §17)
      straightToWallCheck();
      break;
    case 5:
      straightCheck(7);  // タイヤ径の調整用。目標の手前で止まったら小さくする
      break;
    case 6:
      // シリアルモニタでセンサ値と電池電圧を確認する(調整モード1のシリアル版)。いずれかのスイッチで調整メニューへ戻る
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      delay(500);
      buzzerEnable(INC_FREQ);
      delay(30);
      buzzerDisable();
      adcView();
      break;
    case 7:
      slalomSequenceCheck();  // S字・旋回直後の直進・U字の連続旋回を一続きに確認
      break;
    case 8:
      // th_approach決定用。(0,0)〜(0,3)を壁で囲んだ環境(開始区画の中心から壁の表面まで624mm)で、
      // 区画境界(0,2)/(0,3)の少し先まで記録し、(0,3)の中心の約9mm先で止まる。機体の先端(中心から55mm)と
      // 壁の間は約20mm残る(STEP8_GUIDE.md §5参照)。壁の距離を変えたらここも変更する
      straightSensorDiag(2.05);
      break;
    case 9:
      slalomTurnCheck(right);  // 単発の旋回の確認(左を確認するときはleftへ変更)
      break;
    case 10:
      sensorCalib();  // 区画境界に置いて、横センサの基準値・しきい値と前センサのしきい値をまとめて測る
      break;
    case 11:
      mapView();  // Flashに保存した迷路をシリアルモニタに表示
      g_misc.buttonOk();
      break;
    default:
      return 1;
      break;
  }

  return 0;
}
