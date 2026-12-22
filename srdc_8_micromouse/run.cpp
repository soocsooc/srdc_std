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

RUN g_run;

// 壁制御のD項で使う誤差の履歴(RUN::interrupt()だけが使う)
static double con_wall_hist[CON_WALL_D_WINDOW_MS];
static int con_wall_hist_idx = 0;
static int con_wall_mode_prev = -1;  // 前回の割り込みで制御に使った壁(bit0:右、bit1:左)。-1は壁制御なし
static double con_wall_d_hold = 0.0;  // D項を止めておく残りの距離[mm]

RUN::RUN()
{
  speed = 0.0;
  accel = 0.0;
  turn_f = 0.0;
  turn_enable = false;
  abort_armed = false;
  aborted = false;
  abort_count = 0;
  wall_hold = false;
}

void RUN::abortArm(void)
{
  abort_armed = false;
  aborted = false;
  abort_count = 0;
  abort_armed = true;
}

void RUN::abortClear(void)
{
  abort_armed = false;
  aborted = false;
}

void RUN::runSetSelect(t_run_set_id id, bool print)
{
  static const char * const name[RUN_SET_NUM] = {"search", "fast", "faster"};
  t_run_set & s = run_set[id];
  search_speed = run_set[RUN_SET_SEARCH].speed;
  max_speed = s.speed;
  search_accel = s.accel;
  fast_accel = s.straight_accel;
  slalom_speed = s.slalom_speed;
  slalom_inner_ratio = s.slalom_inner_ratio;
  slalom_outer_gain = s.slalom_outer_gain;
  slalom_ramp_len = s.slalom_ramp_len;
  slalom_tread_width = s.slalom_tread_width;
  slalom_entry_extra = s.slalom_entry_extra;
  slalom_exit_extra = s.slalom_exit_extra;
  slalom_settle_len = s.slalom_settle_len;
  slalom_front_th = s.slalom_front_th;
  slalomParamUpdate(print ? name[id] : nullptr);
  s.slalom_inner_ratio = slalom_inner_ratio;
  s.slalom_outer_gain = slalom_outer_gain;
  s.slalom_ramp_len = slalom_ramp_len;
  s.slalom_offset = slalom_offset;
}

// 1kHzの制御割り込み(onTimer0)から呼ばれ、RUN::interrupt()で速度と壁制御を更新する
void controlInterrupt(void) { g_run.interrupt(); }

void RUN::interrupt(void)
{
  // スイッチによる強制終了(設計メモ §8)。ABORT_HOLD_MS続けて押されていたらパルスを止める。
  // 走行関数の待ちループはabortedを見て抜ける
  if (abort_armed && !aborted) {
    abort_count = switchPressed() ? abort_count + 1 : 0;
    if (abort_count >= ABORT_HOLD_MS) {
      aborted = true;
      stepperStop();
    }
  }

  // 割り込み周期ごとに速度を更新し、上下限で制限

  speed += accel;

  if (speed > upper_speed_limit) {
    speed = upper_speed_limit;
  }
  if (speed < lower_speed_limit) {
    speed = lower_speed_limit;
  }

  // 壁制御が有効なときは左右の壁誤差から左右速度を補正
  if (con_wall.enable == true) {
    // 左の壁誤差に基準値の比(右/左)を掛けて右の大きさにそろえる
    const double lr_ratio = (g_sensor.sen_l.ref > 0)
                              ? (double)g_sensor.sen_r.ref / g_sensor.sen_l.ref
                              : 1.0;
    const double error_r = g_sensor.sen_r.error;
    const double error_l = g_sensor.sen_l.error * lr_ratio;
    if ((g_sensor.sen_r.is_control == true) && (g_sensor.sen_l.is_control == true)) {
      con_wall.error = error_r - error_l;
    } else {
      con_wall.error = 2.0 * (error_r - error_l);
      // 走り出しの直後は、片壁では壁から離れる向きの補正だけを使う。区画中心の近くでは、壁のない側も柱や
      // 隣の区画の壁を読んで壁ありになり、その壁へ寄せてしまうため(設計メモ §18)。誤差が正なら右の壁に寄りすぎている
      if (wall_hold) {
        const bool right_only = g_sensor.sen_r.is_control;
        if (right_only ? (con_wall.error < 0.0) : (con_wall.error > 0.0)) con_wall.error = 0.0;
      }
    }
    // D項: CON_WALL_D_WINDOW_MS前の誤差との差から変化率[1/s]を求める。センサは別のタスクが更新し、
    // 1msごとの差では更新のずれで値が跳ねるため、間隔をあけて差をとる。
    // 制御に使う壁が変わると誤差が段差で変わるので、そのときと壁制御の開始時は履歴を今の誤差で埋め直す。
    // 壁が見え始めた直後はセンサの値が横の動きと関係なく急に上がるため、CON_WALL_D_HOLD_MM走るまでD項を止める
    const int mode = (g_sensor.sen_r.is_control ? 1 : 0) | (g_sensor.sen_l.is_control ? 2 : 0);
    if (mode != con_wall_mode_prev) {
      for (int i = 0; i < CON_WALL_D_WINDOW_MS; i++) con_wall_hist[i] = con_wall.error;
      con_wall_mode_prev = mode;
      con_wall_d_hold = CON_WALL_D_HOLD_MM;
    }
    double d_error =
      (con_wall.error - con_wall_hist[con_wall_hist_idx]) * (1000.0 / CON_WALL_D_WINDOW_MS);
    if (con_wall_d_hold > 0.0) {
      con_wall_d_hold -= 0.001 * speed;
      d_error = 0.0;
    }
    con_wall_hist[con_wall_hist_idx] = con_wall.error;
    con_wall_hist_idx = (con_wall_hist_idx + 1) % CON_WALL_D_WINDOW_MS;
    // P項は速度に比例させ、D項は時間の微分のまま足す。走った距離で見ると
    // control = 0.001 × speed × kp × (error + (kd / kp) × d(error)/dx) となり、速度によらず同じ形で収束する
    con_wall.control = 0.001 * (speed * con_wall.kp * con_wall.error + con_wall.kd * d_error);
    speed_target_r = speed + con_wall.control;
    speed_target_l = speed - con_wall.control;
  } else if (turn_enable == true) {
    con_wall_mode_prev = -1;
    // スラローム中: 外輪を増速し、内輪を減速する(turn_fは旋回ループが外輪の走行距離から更新、設計メモ §3)
    double outer = speed * (1.0 + slalom_outer_gain * turn_f);
    double inner = speed * (1.0 - (1.0 - slalom_inner_ratio) * turn_f);
    // 内輪がMIN_SPEEDで頭打ちになると軌跡がずれるため、左右の速度比を保って持ち上げる(設計メモ §3)
    if (inner < MIN_SPEED) {
      const double k = min(SLALOM_MIN_SPEED_SCALE_MAX, MIN_SPEED / max(inner, 1.0));
      outer *= k;
      inner *= k;
    }
    speed_target_r = (turn_sign > 0) ? outer : inner;
    speed_target_l = (turn_sign > 0) ? inner : outer;
  } else {
    // 壁制御を使わない回転中は左右を同じ速度にする
    con_wall_mode_prev = -1;
    speed_target_r = speed;
    speed_target_l = speed;
  }

  // 補正後の速度が最低速度を下回らないようにする
  if (speed_target_r < MIN_SPEED) speed_target_r = MIN_SPEED;
  if (speed_target_l < MIN_SPEED) speed_target_l = MIN_SPEED;

  // 走行ログ(設計メモ §16)
  logSample(
    speed, speed_target_l, speed_target_r, con_wall.enable, turn_enable, con_wall.error, turn_f);
}

void RUN::dirSet(t_CW_CCW dir_left, t_CW_CCW dir_right)
{
  stepperDirSet(dir_left == MOT_FORWARD, dir_right == MOT_FORWARD);
}

// 走行パルスのカウンタをクリア
void RUN::counterClear(void) { stepperCounterClear(); }

// 左右の速度[mm/s]をパルス周波数に変換して出力する
// 強制終了の後は、パルスを出し直さない(設計メモ §8)
void RUN::speedSet(double l_speed, double r_speed)
{
  if (aborted) return;
  stepperHzSet(l_speed / pulse, r_speed / pulse);
}

// 速度をl_speedに固定し、パルスカウンタを0にして等速で走り続ける
void RUN::stay(float l_speed)
{
  controlInterruptStop();
  speed = (double)l_speed;
  lower_speed_limit = (double)l_speed;
  upper_speed_limit = (double)l_speed;
  accel = 0.0;
  counterClear();
  speedSet(l_speed, l_speed);
  controlInterruptStart();
}

// 左右の走行パルスの合計と走行距離を取得
void RUN::stepGet(void)
{
  int l, r;
  stepperCounterGet(&l, &r);
  step_lr = abs(l) + abs(r);
  step_lr_len = (int)((float)step_lr / 2.0 * pulse);
}

// 左右の走行パルスを符号付きで個別に取得(スラロームの並進量・回転量の分離用)
void RUN::stepGetLR(void) { stepperCounterGet(&step_l, &step_r); }

// モータを停止し、機体が止まるまで待つ
void RUN::stop(void)
{
  stepperStop();
  if (aborted) return;  // 強制終了の後は、残りの走行関数をすぐ終える
  delay(stop_wait_ms);
}

// init_speedからmax_spまで加速して直進し、残りの距離が制動距離を切ったらfinish_speedまで減速する。
// finish_speedがMIN_SPEEDなら止まり、それ以外は等速のまま終える。accが0ならsearch_accelで加減速する。
// finish_speedがinit_speedより速いときは、accでfinish_speedまで上げる。距離が足りず届かなければ、
// 届いた速度のまま終える(設計メモ §2)。front_thで打ち切ったときは、その時点の速度のまま次の動作へつなぐ(設計メモ §11)
void RUN::straight(int len, int init_speed, int max_sp, int finish_speed, float acc, int front_th)
{
  int obj_step;
  if (acc <= 0.0f) acc = search_accel;
  th_reached = false;
  // 距離では区画境界の手前でも、前壁がしきい値に届いたら区画境界に着いたとみなす
  auto frontReached = [&]() {
    return (front_th > 0) && ((len - step_lr_len) <= DYNAMIC_EARLY_MAX) && g_sensor.sen_f.is_wall &&
           (g_sensor.sen_f.value >= front_th);
  };

  // 走行パラメータを設定してから割り込み制御を開始
  controlInterruptStop();
  upper_speed_limit = (double)max(max_sp, finish_speed);
  accel = (double)acc;

  if (init_speed < MIN_SPEED) {
    speed = (double)MIN_SPEED;
  } else {
    speed = (double)init_speed;
  }
  if (finish_speed < MIN_SPEED) {
    finish_speed = MIN_SPEED;
  }
  // 下限をfinish_speedにすると、始めの速度より速いときに一気に上がるので、遅い方にする
  lower_speed_limit = min((double)speed, (double)finish_speed);

  con_wall.enable = true;
  speedSet(speed, speed);
  dirSet(MOT_FORWARD, MOT_FORWARD);
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if (frontReached()) {
      th_reached = true;
      break;
    }
    if (
      // 残り距離で減速開始位置を判定
      (int)(len - step_lr_len) <
      (int)(((speed * speed) - ((double)finish_speed * finish_speed)) / (2.0 * 1000.0 * acc))) {
      break;
    }
  }

  // finish_speedに届いていなければ、残りも加速を続ける
  if (speed >= finish_speed) {
    lower_speed_limit = (double)finish_speed;
    accel = -1.0 * acc;
  }

  while (!th_reached) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if (frontReached()) {
      th_reached = true;
      break;
    }
    if (step_lr > obj_step) {
      break;
    }
  }

  // 次の動作へつなげる速度があれば停止せず、その速度を維持。打ち切ったときはfinish_speedまで
  // 下がりきっていないので、急に下げずにその速度でつなぐ(スラロームが旋回中にslalom_speedまで下げる)
  if (finish_speed == MIN_SPEED) {
    stop();
  } else if (th_reached) {
    stay((float)speed);
  } else {
    stay(min((double)speed, (double)finish_speed));
  }
}

// スラロームの前の直進。減速を区画境界のslalom_settle_len手前で終え、残りを等速で走る。速い直進から減速した
// 直後に曲がると、減速の慣性が残ったまま旋回に入るため(設計メモ §3)。等速の区間は直進の半分までにする
void RUN::straightToSlalom(int len, int max_sp, float acc)
{
  const int settle = constrain((int)slalom_settle_len, 0, len / 2);
  // 直進は距離だけで区画をつなぐので、前の旋回のずれで先へ進みすぎていると曲がり始めが遅れる。
  // 前壁がslalom_front_thに届いたら、そこを区画境界とみなして直進を終える(設計メモ §11)
  straight(len - settle, (int)speed, max_sp, slalom_speed, acc, slalomFrontTh());
  if ((settle > 0) && !aborted && !th_reached) oneStep(settle, (int)speed);
}

int RUN::slalomFrontTh(void) const
{
  if (slalom_front_th <= 0) return 0;
  // セットごとのベース値にsen_ratioを掛ける。速いセットほどセンサの遅れで値が小さく出るので、低い値にしてある
  return (int)(((long)slalom_front_th * g_sensor.ratio_pct + 50) / 100);
}

// 最小速度から指定速度まで加速して直進。止まった区画中心から走り出すので、横センサが前方の柱や
// 隣の区画の壁を読む間(accel_wall_hold[mm])は、片壁で壁から離れる向きの補正だけを使う(設計メモ §18)
void RUN::accelerate(int len, int finish_speed)
{
  int obj_step;

  controlInterruptStop();
  accel = search_accel;
  lower_speed_limit = (double)MIN_SPEED;
  speed = (double)MIN_SPEED;
  upper_speed_limit = (double)finish_speed;
  con_wall.enable = true;
  wall_hold = (accel_wall_hold > 0);
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  counterClear();
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    if (wall_hold && (step_lr_len >= accel_wall_hold)) wall_hold = false;
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if (step_lr > obj_step) {
      break;
    }
  }

  wall_hold = false;
  // 距離が足りずfinish_speedに届かなければ、届いた速度のまま次の動作へつなぐ(設計メモ §2)
  stay(min((double)speed, (double)finish_speed));
}

// 指定速度で一定距離を直進。edge_originを渡すと壁切れ補正をする(設計メモ §17)
void RUN::oneStep(int len, int init_speed, int edge_origin)
{
  int obj_step;

  controlInterruptStop();
  accel = 0.0;
  upper_speed_limit = (double)init_speed;
  lower_speed_limit = (double)init_speed;
  speed = (double)init_speed;
  con_wall.enable = true;
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  obj_step = (int)((float)len * 2.0 / pulse);
  edgeBegin(edge_origin, false);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if (edgeCheck()) obj_step = (int)(((float)len - edge_shift) * 2.0 / pulse);
    if (step_lr > obj_step) {
      break;
    }
  }

  stay(init_speed);
}

// 指定速度から減速して停止。front_stop=trueなら、前センサの値がfront_stop_thに届いた所を
// 止まる位置のfront_stop_remain[mm]手前とみなして、止まる距離を合わせる。また、残りが
// FRONT_WALL_CTRL_OFF_LENを切った所で横の壁制御を止める(設計メモ §19)
void RUN::decelerate(int len, float init_speed, bool front_stop)
{
  int obj_step;
  float len_eff = (float)len;  // 前壁で合わせた後の目標距離[mm]
  bool front_done = !front_stop || (front_stop_th <= 0);
  const int th_stop = (int)(((long)front_stop_th * g_sensor.ratio_pct + 50) / 100);
  // 前センサの値がth_stopに届いたら、目標距離を今の距離+front_stop_remainにする。ずれが
  // FRONT_STOP_CORR_MAXを超えるときは読み違いとみなして使わない。減速中なら、新しい残りの距離で
  // 止まり切れる減速度にし直す
  auto frontStopCheck = [&](bool braking) {
    if (front_done || (g_sensor.sen_f.value < th_stop)) return;
    front_done = true;
    const float target = (float)step_lr_len + front_stop_remain;
    if (fabsf(target - (float)len) > FRONT_STOP_CORR_MAX) return;
    len_eff = target;
    obj_step = (int)(len_eff * 2.0f / pulse);
    if (braking) {
      const double rem = (double)front_stop_remain;
      double a = (speed * speed - (double)MIN_SPEED * MIN_SPEED) / (2.0 * 1000.0 * rem);
      a = constrain(a, FRONT_STOP_ACCEL_MIN * search_accel, FRONT_STOP_ACCEL_MAX * search_accel);
      accel = -a;
    }
  };

  // 横センサが前壁の角や次の区画の壁を読んで壁ありになり、ない壁へ寄せるのを防ぐため、止まる直前は壁制御を止める
  auto wallCtrlCheck = [&]() {
    if (!front_stop || !con_wall.enable) return;
    if ((len_eff - step_lr_len) < FRONT_WALL_CTRL_OFF_LEN) con_wall.enable = false;
  };

  controlInterruptStop();
  accel = search_accel;
  upper_speed_limit = init_speed;
  speed = init_speed;
  lower_speed_limit = MIN_SPEED;
  con_wall.enable = true;
  dirSet(MOT_FORWARD, MOT_FORWARD);
  speedSet(speed, speed);
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    frontStopCheck(false);
    wallCtrlCheck();
    if (
      // 停止に必要な距離へ入ったら減速を開始
      (int)(len_eff - step_lr_len) <
      (int)(((speed * speed) - (MIN_SPEED * MIN_SPEED)) / (2.0 * 1000.0 * accel))) {
      break;
    }
  }

  accel = -1 * search_accel;

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    frontStopCheck(true);
    wallCtrlCheck();
    if (step_lr > obj_step) {
      break;
    }
  }

  stop();
}

// --- 壁切れ補正(設計メモ §17) ---------------------------------------------
// 横壁が切れた瞬間の位置は、区画境界からedge_pos_r/l[mm]と決まっている。等速で走る間に見つけたら、
// 一番近い区画の壁切れ位置とのずれのEDGE_GAIN倍だけ位置を直し、走行関数の目標距離を縮める(延ばす)

// 走行関数の開始時に呼ぶ。originはカウンタが0の位置の区画境界からの距離[mm]
void RUN::edgeBegin(int origin, bool log)
{
  edge_origin = origin;
  edge_log = log;
  edge_shift = 0.0f;
  edge_last_k = INT_MIN;
  edge_prev_r = g_sensor.sen_r.is_wall;
  edge_prev_l = g_sensor.sen_l.is_wall;
  // 開始時に見えている壁は、前の走行関数から続いているので、十分な長さがあるとみなす
  edge_since_r = edge_since_l = -EDGE_WALL_MIN_LEN;
}

// 走行のループでstepGet()の後に呼ぶ。位置を直したらtrue(呼び出し側は目標のパルス数を作り直す)
bool RUN::edgeCheck(void)
{
  if ((edge_origin == EDGE_ORIGIN_OFF) && !edge_log) return false;
  // 左右が同じ位置で切れたときは、先に見た方だけで直す(edgeSide()が同じ区画で2回直さない)
  const bool r = edgeSide(g_sensor.sen_r.is_wall, edge_prev_r, edge_since_r, edge_pos_r, 'R');
  const bool l = edgeSide(g_sensor.sen_l.is_wall, edge_prev_l, edge_since_l, edge_pos_l, 'L');
  return r || l;
}

// 片側の横壁を調べる。壁がEDGE_WALL_MIN_LEN以上続いてから切れたら壁切れとし、ずれがEDGE_WINDOW以内なら
// edge_shiftを直してtrueを返す。edge_logなら、補正しないときも区画境界からの位置をSerialへ出す
bool RUN::edgeSide(bool is_wall, bool & prev, int & since, short pos, char side)
{
  if (is_wall && !prev) since = step_lr_len;
  const bool fell = prev && !is_wall && ((step_lr_len - since) >= EDGE_WALL_MIN_LEN);
  prev = is_wall;
  if (!fell) return false;

  // ログの位置は補正を含まないカウンタの値で出す(edge_pos_r/lの測定用)。補正しない走行は区画境界から始まるとみなす
  const int origin = (edge_origin == EDGE_ORIGIN_OFF) ? 0 : edge_origin;
  if (edge_log) {
    Serial.printf(
      "edge %c len=%d pos=%d\r\n", side, step_lr_len,
      ((origin + step_lr_len) % SECTION + SECTION) % SECTION);
  }
  if ((edge_origin == EDGE_ORIGIN_OFF) || (pos <= 0)) return false;

  const float p = (float)(origin + step_lr_len) + edge_shift;  // 補正後の区画境界からの位置
  const int k = (int)lroundf((p - pos) / SECTION);
  if (k == edge_last_k) return false;
  const float delta = (float)(k * SECTION + pos) - p;
  if (fabsf(delta) > EDGE_WINDOW) return false;
  edge_shift += EDGE_GAIN * delta;
  edge_last_k = k;
  if (edge_log) Serial.printf("edge %c delta=%.1f shift=%.1f\r\n", side, delta, edge_shift);
  return true;
}

// len[mm]の減速で止まり切れる速度(search_speed上限)。decelerate()が減速し切れず急停止するのを防ぐ
int RUN::stoppableSpeed(int len)
{
  float v_stop = sqrt(MIN_SPEED * MIN_SPEED + 2.0 * 1000.0 * search_accel * len);
  return (int)min((float)search_speed, v_stop);
}

// 指定方向へ90度単位で回転
void RUN::rotate(t_local_direction dir, int times)
{
  int obj_step;
  unsigned long start_ms = millis();
  bool timed_out = false;

  controlInterruptStop();
  accel = turn_accel;
  upper_speed_limit = search_speed;
  lower_speed_limit = MIN_SPEED;
  speed = MIN_SPEED;
  con_wall.enable = false;
  obj_step = (int)(tread_width * PI / 4.0 * (float)times * 2.0 / pulse);

  // 左右モーターを逆方向に回してその場で旋回
  switch (dir) {
    case right:
      dirSet(MOT_FORWARD, MOT_BACK);
      break;
    case left:
      dirSet(MOT_BACK, MOT_FORWARD);
      break;
    default:
      dirSet(MOT_FORWARD, MOT_FORWARD);
      break;
  }
  speedSet(MIN_SPEED, MIN_SPEED);
  counterClear();
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if ((millis() - start_ms) > TURN_TIMEOUT_MS) {
      timed_out = true;
      break;
    }
    if (
      // 回転の残り距離から減速開始位置を判定
      (int)((tread_width * PI / 4.0 * times) - step_lr_len) <
      (int)(((speed * speed) - (MIN_SPEED * MIN_SPEED)) / (2.0 * 1000.0 * accel))) {
      break;
    }
  }

  if (!timed_out) {
    accel = -1.0 * turn_accel;

    while (1) {
      stepGet();
      speedSet(speed_target_l, speed_target_r);
      if (aborted) break;
      if ((millis() - start_ms) > TURN_TIMEOUT_MS) {
        timed_out = true;
        break;
      }
      if (step_lr > obj_step) {
        break;
      }
    }
  }

  stop();

  // 基板の接触不良などでstep_lr_lenが進まず、回転が終わらないときに止める(設計メモ §8)
  if (timed_out) {
    buzzerEnable(400);
    delay(200);
    buzzerDisable();
  }
}

// 旋回の強さfを外輪の走行距離s_outから求める。外輪が全体でs_total走る間に、入口と出口を同じ傾き
// (ramp_lenで0⇔1)にした前後対称な台形にする(設計メモ §3)
static double slalomProfile(double s_out, double s_total, double ramp_len)
{
  const double f = min(1.0, min(s_out, s_total - s_out) / ramp_len);
  return max((double)SLALOM_F_MIN, f);
}

// 旋回の強さfのとき、外輪が1mm進む間に曲がる角度×トレッド幅
static double slalomTurnRate(double f, double inner_ratio, double outer_gain)
{
  const double outer = 1.0 + outer_gain * f;
  const double inner = 1.0 - (1.0 - inner_ratio) * f;
  return (outer - inner) / outer;
}

// fを上げる区間(f=max(F_MIN, s/ramp_len))で外輪が0→s_end(≦ramp_len)走る間の旋回角[rad]。
// 旋回開始時にも呼ぶため、f=s/ramp_lenの区間は解析的に積分する
double RUN::slalomRampAngle(double s_end)
{
  const double len = slalom_ramp_len;
  const double s_min = min(s_end, SLALOM_F_MIN * len);  // f=F_MINで一定の区間
  const double a = slalom_outer_gain + 1.0 - slalom_inner_ratio;
  const double b = slalom_outer_gain;
  // a·(s/len)/(1+b·s/len)の原始関数
  auto prim = [&](double s) {
    if (b < 1e-6) return a * s * s / (2.0 * len);
    return a / b * (s - len / b * log(1.0 + b * s / len));
  };
  double th = slalomTurnRate(SLALOM_F_MIN, slalom_inner_ratio, slalom_outer_gain) * s_min;
  if (s_end > s_min) th += prim(s_end) - prim(s_min);
  return th / slalomTread();
}

// obj_th[rad]曲がるときの外輪の走行距離[mm]。台形なら旋回角が距離の一次式になるので直接求め、
// fを上げ下げする区間だけで曲がりきる三角形なら二分法で求める(設計メモ §3)
double RUN::slalomLength(double obj_th)
{
  const double len = slalom_ramp_len;
  if (obj_th >= 2.0 * slalom_ramp_th) {
    const double rate = slalomTurnRate(1.0, slalom_inner_ratio, slalom_outer_gain);
    return 2.0 * len + (obj_th - 2.0 * slalom_ramp_th) * slalomTread() / rate;
  }
  double lo = 0.0, hi = 2.0 * len;
  for (int i = 0; i < 30; i++) {
    const double mid = (lo + hi) / 2.0;
    if (2.0 * slalomRampAngle(mid / 2.0) < obj_th) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return hi;
}

// 停止せず外輪の増速と内輪の減速で指定角度[度]曲がる。軌跡は速度によらない。並進速度は
// slalom_speedより速ければslalom_speedまで下げ、そのまま次の動作へつなげる(設計メモ §3)
void RUN::slalom(t_local_direction dir, float angle)
{
  const double obj_th = (double)angle * PI / 180.0;
  const double s_total = slalomLength(obj_th);
  unsigned long start_ms = millis();
  bool timed_out = false;
  double s_out = 0.0;

  controlInterruptStop();
  con_wall.enable = false;
  turn_sign = (dir == left) ? 1 : -1;

  accel = -search_accel;
  upper_speed_limit = speed;
  lower_speed_limit = min((double)slalom_speed, (double)speed);

  turn_f = SLALOM_F_MIN;
  turn_enable = true;

  dirSet(MOT_FORWARD, MOT_FORWARD);
  counterClear();
  controlInterruptStart();

  while (1) {
    stepGetLR();
    s_out = (double)((turn_sign > 0) ? step_r : step_l) * pulse;
    const double th = fabs((double)(step_r - step_l)) * pulse / slalomTread();
    // s_totalを過ぎても角度が足りなければF_MINで回り続ける
    turn_f = slalomProfile(s_out, s_total, slalom_ramp_len);
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if ((millis() - start_ms) > TURN_TIMEOUT_MS) {
      timed_out = true;
      break;
    }
    if (th >= obj_th) {
      break;
    }
  }

  turn_enable = false;
  turn_f = 0.0;
  accel = 0.0;

  // 基板の接触不良等でパルス数が進まず旋回が終わらない場合は強制停止する(設計メモ §8)
  if (timed_out) {
    lower_speed_limit = MIN_SPEED;
    upper_speed_limit = MIN_SPEED;
    stop();
    buzzerEnable(400);
    delay(200);
    buzzerDisable();
  } else {
    lower_speed_limit = speed;
    upper_speed_limit = speed;
  }

  // straight()等は開始時にcounterClear()しない前提のため、ここで明示的にクリアする(設計メモ §2)
  counterClear();
}

// 区画境界から次の区画境界までを1動作で90度曲がる(設計メモ §3)
void RUN::slalomCell(t_local_direction dir, bool show_phase)
{
  const int base = (int)(HALF_SECTION - slalom_offset + 0.5f);
  // 旋回の入口と出口の位置を合わせるため、前後の直進にslalom_entry_extraとslalom_exit_extraを足す(設計メモ §3)
  const int pre = max(0, base + slalom_entry_extra);
  if (show_phase) ledSet(LED_PHASE_STRAIGHT);
  if (pre > 0) oneStep(pre, (int)speed);
  if (show_phase) ledSet(LED_PHASE_SLALOM);
  slalom(dir, 90);
  if (show_phase) ledSet(LED_PHASE_STRAIGHT);
  const int post = max(0, base + slalom_exit_extra);
  if (post > 0) oneStep(post, (int)speed);
}

// スラロームの形のパラメータを範囲内に収め、90度旋回の張り出しslalom_offsetを、slalomProfile()の
// fを数値積分して求める(設計メモ §3)
void RUN::slalomParamUpdate(const char * label)
{
  if ((slalom_inner_ratio < 0.0f) || (slalom_inner_ratio > SLALOM_INNER_RATIO_MAX)) {
    slalom_inner_ratio = SLALOM_INNER_RATIO_INIT;
  }
  if ((slalom_outer_gain < 0.0f) || (slalom_outer_gain > SLALOM_OUTER_GAIN_MAX)) {
    slalom_outer_gain = SLALOM_OUTER_GAIN_INIT;
  }
  if ((slalom_ramp_len < 1.0f) || (slalom_ramp_len > SLALOM_RAMP_LEN_MAX)) {
    slalom_ramp_len = SLALOM_RAMP_LEN_INIT;
  }

  slalom_ramp_th = (float)slalomRampAngle(slalom_ramp_len);

  const double obj_th = PI / 2.0;
  const double s_total = slalomLength(obj_th);
  const double ds = 0.1;  // 外輪の走行距離の刻み[mm]
  double th = 0.0, s_out = 0.0, fwd = 0.0, side = 0.0;
  while ((th < obj_th) && (s_out < 1000.0)) {
    const double f = slalomProfile(s_out + ds / 2.0, s_total, slalom_ramp_len);
    const double outer = 1.0 + slalom_outer_gain * f;
    const double inner = 1.0 - (1.0 - slalom_inner_ratio) * f;
    const double dth = (outer - inner) / outer * ds / slalomTread();
    const double dc = (outer + inner) / (2.0 * outer) * ds;
    fwd += dc * cos(th + dth / 2.0);
    side += dc * sin(th + dth / 2.0);
    th += dth;
    s_out += ds;
  }
  slalom_offset = (float)fwd;
  if (label == nullptr) return;
  // 前後対称なのでfwdとsideは一致する(確認用に両方出す)。行の頭の形はgui_simが読むので変えない
  Serial.printf(
    "slalom_offset = %.1f mm (%s, side %.1f mm, len %.1f mm)\r\n", slalom_offset, label, side,
    s_total);
  if (slalom_offset > HALF_SECTION) {
    Serial.printf("warning: slalom_offset(%s) exceeds HALF_SECTION\r\n", label);
  }
}

// 指定方向(前進/後退)へ一定速度で指定距離だけ動いて停止する
// (Uターンの位置補正など、小さな直線動作用。呼び出し前に停止していることが前提)
void RUN::moveFixed(t_CW_CCW dir, int len, int spd)
{
  int obj_step;

  controlInterruptStop();
  accel = 0.0;
  upper_speed_limit = (double)spd;
  lower_speed_limit = (double)spd;
  speed = (double)spd;
  con_wall.enable = false;
  dirSet(dir, dir);
  speedSet(spd, spd);
  counterClear();
  obj_step = (int)((float)len * 2.0 / pulse);
  controlInterruptStart();

  while (1) {
    stepGet();
    speedSet(speed_target_l, speed_target_r);
    if (aborted) break;
    if (step_lr > obj_step) {
      break;
    }
  }

  stop();
}

// 行き止まりUターン: (90度旋回->バック->前進)×2で180度回転し、縦横の位置を中心へ補正する。
// rotate(right,2)の代わりに使う。前後の減速・加速は呼び出し側が行う
void RUN::uTurn(t_local_direction dir)
{
  rotate(dir, 1);
  moveFixed(MOT_BACK, uturn_back_len, uturn_speed);
  moveFixed(MOT_FORWARD, wall_return_len, uturn_speed);
  rotate(dir, 1);
  moveFixed(MOT_BACK, uturn_back_len, uturn_speed);
  moveFixed(MOT_FORWARD, wall_return_len, uturn_speed);
}