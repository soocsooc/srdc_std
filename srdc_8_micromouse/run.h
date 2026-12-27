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

#ifndef SRC_RUN_H_
#define SRC_RUN_H_

#include "map_manager.h"  // t_local_direction
#include "parameter.h"    // EDGE_ORIGIN_OFF

typedef struct
{
  double control;
  double error;
  double kp;
  double kd;
  bool enable;
} t_control;

typedef enum { MOT_FORWARD = 1, MOT_BACK = 2 } t_CW_CCW;

// 走行パラメータのセット。探索(モード1〜3と、モード4・5の復路)、最短(モード4・5の往路)、最速(モード8)
typedef enum { RUN_SET_SEARCH = 0, RUN_SET_FAST, RUN_SET_FASTER, RUN_SET_NUM } t_run_set_id;

// セットごとに持つ値。runSetSelect()でRUNの同じ名前の変数へ写して使う(設計メモ §12)
typedef struct
{
  short speed;  // 探索は速度の上限(search_speed)、最短・最速は直進区間の最高速度(max_speed)[mm/s]
  float accel;  // 半区画の加減速度(search_accel)[m/s^2]
  float straight_accel;  // 直進区間の加速度(fast_accel)[m/s^2]。探索のセットでは使わない
  short slalom_speed;
  float slalom_inner_ratio;
  float slalom_outer_gain;
  float slalom_ramp_len;
  float slalom_tread_width;
  short slalom_entry_extra;
  short slalom_exit_extra;
  short slalom_settle_len;
  short slalom_front_th;
  float slalom_offset;  // 張り出し[mm](runSetSelect()で計算)
} t_run_set;

class RUN
{
private:
public:
  volatile double accel;
  volatile double speed;
  volatile double speed_target_r;
  volatile double speed_target_l;
  volatile double upper_speed_limit;
  volatile double lower_speed_limit;
  // 3つのセット(添字はt_run_set_id)と、調整モードで使うセット
  t_run_set run_set[RUN_SET_NUM];
  short adjust_set;
  // 以下のsearch_accel〜slalom_front_thは、今選んでいるセットの値(runSetSelect()で写す)。
  // search_speedだけはどのセットでも探索の値(最短の曲がり角の速度とrotate()の上限に使う)
  float search_accel;
  short search_speed;
  short max_speed;
  short slalom_speed;  // slalom()の旋回中の速度[mm/s](外輪の基準)
  float turn_accel;
  float fast_accel;  // 最短走行で複数区画をまとめて走るstraight()の加速度[m/s^2]
  // slalom()の旋回の形(設計メモ §3)。内輪の最低速度比、外輪の増速率、fを0→1にする外輪の走行距離[mm]
  float slalom_inner_ratio;
  float slalom_outer_gain;
  float slalom_ramp_len;
  float slalom_offset;  // 90度旋回の前後の張り出し[mm](slalomParamUpdate()で計算)
  float slalom_ramp_th;  // fを0→1へ上げる間に曲がる角度[rad](slalomParamUpdate()で計算)
  short uturn_back_len;  // uTurn()のバック距離[mm]
  short wall_return_len;  // 壁に当てた後、区画中心へ戻る前進距離[mm](uTurn()・走行開始時)
  short uturn_speed;  // uTurn()のバック/前進の速度[mm/s]
  // 横壁が切れたと判定する区画境界からの位置[mm]。0ならその側では壁切れ補正をしない(設計メモ §17)
  short edge_pos_r;
  short edge_pos_l;
  // accelerate()で走り出してから、片壁の壁制御で壁から離れる向きの補正だけを使う距離[mm]。0なら制限しない(設計メモ §18)
  short accel_wall_hold;
  short stop_wait_ms;  // stop()で機体が止まるまで待つ時間[ms]
  // 減速中に前センサの値がfront_stop_th(ベース値)に届いた所を、止まる位置のfront_stop_remain[mm]手前とみなす。
  // front_stop_thが0なら合わせない(設計メモ §19)
  short front_stop_th;
  short front_stop_remain;
  t_control con_wall;

  float tire_diameter;
  float tread_width;
  // スラロームの旋回角の計算に使うトレッド幅[mm]。0ならtread_widthを使う(設計メモ §3)
  float slalom_tread_width;
  // slalomCell()の旋回前の直進(HALF_SECTION − slalom_offset)に足す距離[mm]。曲がり始めが手前のとき正にする(設計メモ §3)
  short slalom_entry_extra;
  // slalomCell()の旋回後の直進(HALF_SECTION − slalom_offset)に足す距離[mm]。出口が手前に偏るとき正にする(設計メモ §3)
  short slalom_exit_extra;
  // スラロームの前の直進で、減速を区画境界のこの距離[mm]手前で終える(straightToSlalom()、設計メモ §3)
  short slalom_settle_len;
  // スラロームの前に前壁で位置を合わせる前センサのしきい値(ベース値、slalomFrontAlign()、設計メモ §4・§11)
  short slalom_front_th;
  float pulse;
  // スイッチによる強制終了(設計メモ §8)。abortArm()の後、制御割り込みがスイッチを見て、押されたら
  // パルスを止めてabortedをtrueにする。以後の走行関数は動かずにすぐ戻る。abortClear()で元に戻す
  volatile bool aborted;
  // trueの間、interrupt()は片壁の壁制御で壁から離れる向きの補正だけを使う(accelerate()の走り出し、設計メモ §18)
  volatile bool wall_hold;

  RUN();
  void abortArm(void);
  void abortClear(void);
  void interrupt(void);
  void counterClear(void);
  // accは加減速の加速度[m/s^2]。0ならsearch_accel。front_thが正なら、残りがDYNAMIC_EARLY_MAX以下で
  // 前壁が見えていて前センサの値がfront_th以上になったところで打ち切る(lastThReached()がtrue、設計メモ §11)
  void straight(
    int len, int init_speed, int max_sp, int finish_speed, float acc = 0.0f, int front_th = 0);
  // スラロームの前の直進。終わりの速度はslalom_speedで、減速をslalom_settle_lenだけ手前で終える。
  // 前壁がslalomFrontTh()に届いたら、距離が残っていても終える(設計メモ §3・§11)
  void straightToSlalom(int len, int max_sp, float acc = 0.0f);
  // 今のセットのslalom_front_thにsen_ratioを掛けた値。0なら前壁で位置を合わせない(設計メモ §4)
  int slalomFrontTh(void) const;
  void accelerate(int len, int finish_speed);
  // edge_originは、カウンタが0の位置が区画境界から何mmか。渡すと壁切れ補正をする(設計メモ §17)
  void oneStep(int len, int init_speed, int edge_origin = EDGE_ORIGIN_OFF);
  // front_stop=trueなら、前壁が見えたときに止まる距離を前センサの値で合わせる(設計メモ §19)
  void decelerate(int len, float init_speed, bool front_stop = false);
  int stoppableSpeed(int len);
  void rotate(t_local_direction dir, int times);
  void slalom(t_local_direction dir, float angle);
  // 区画境界から次の区画境界までを1動作で90度曲がる(区画中心の前後slalom_offsetで旋回、設計メモ §3)
  // show_phase=trueなら、直進中とスラローム中でLEDの表示を変える(LED_PHASE_*、調整モード3・9)
  void slalomCell(t_local_direction dir, bool show_phase = false);
  // スラロームの形のパラメータの範囲チェックとslalom_offsetの再計算。labelがnullptrでなければ、
  // 計算したslalom_offsetをlabel(セット名)を付けてシリアルへ出す
  void slalomParamUpdate(const char * label = nullptr);
  // セットの値を今の値へ写し、slalomParamUpdate()を呼ぶ。範囲外で初期値に戻した形の値と
  // slalom_offsetはセットへ書き戻す(設計メモ §12)。printがtrueならslalom_offsetを表示する(paramApply()で使う)
  void runSetSelect(t_run_set_id id, bool print = false);
  // スラロームで使うトレッド幅[mm]。slalom_tread_widthが0ならtread_width
  double slalomTread(void) const
  {
    return (slalom_tread_width > 0.0f) ? slalom_tread_width : tread_width;
  }
  void uTurn(t_local_direction dir);
  // 前センサの値がthを超えたら区画境界に着いたとみなすoneStep()。max_lenは距離の上限で、走り切った
  // 時点で前壁が見えていれば(値がth_wallを超えていれば)最大extend_len[mm]延ばす(設計メモ §4)。
  // th_min_len[mm]を走るまではthで終えない(設計メモ §18)。edge_originはoneStep()と同じ(設計メモ §17)。
  // debug_log=trueならログを出し、スイッチで中断できる(中断したらtrue)
  bool oneStepDynamic(
    int max_len, int init_speed, int th, bool debug_log = false, int extend_len = 0,
    int edge_origin = EDGE_ORIGIN_OFF, int th_min_len = 0);
  // 走行開始時に位置を合わせる。後ろの壁に当ててからwall_return_len前進する。
  // uTurn()と同じuturn_back_len/wall_return_len/uturn_speedを使う(設計メモ §6)
  void alignStartPosition(void);
  // 走行開始時の加速。align=trueなら先にalignStartPosition()で区画中心へ合わせる(設計メモ §6)
  void startAccelerate(int len, int finish_speed, bool align = true);
  // 直前の走行関数がループを抜けた時点の走行距離[mm]。stay()でカウンタを0にしても残る
  int lastLenGet(void) const { return step_lr_len; }
  // 直前のoneStepDynamic()・straight()が、前センサの値がしきい値を超えて終えたならtrue(距離の上限や中断ならfalse)
  bool lastThReached(void) const { return th_reached; }
  // 直前の走行関数で壁切れ補正が直した距離[mm]。正なら、カウンタより先にいる(設計メモ §17)
  float lastEdgeShift(void) const { return edge_shift; }

private:
  int step_lr_len, step_lr;
  bool th_reached;
  // 壁切れ補正の状態(設計メモ §17)。edgeBegin()で初期化し、走行のループでedgeCheck()を呼ぶ
  int edge_origin;  // カウンタが0の位置の区画境界からの距離[mm]。EDGE_ORIGIN_OFFなら補正しない
  bool edge_log;    // 見つけた壁切れをSerialへ出す
  float edge_shift;  // 補正で直した距離の合計[mm]
  int edge_last_k;   // 最後に補正した区画の番号。1区画で1回だけ補正する
  bool edge_prev_r, edge_prev_l;   // 前回見た横壁の有無
  int edge_since_r, edge_since_l;  // 横壁が見え始めた走行距離[mm]
  void edgeBegin(int origin, bool log);
  bool edgeCheck(void);
  bool edgeSide(bool is_wall, bool & prev, int & since, short pos, char side);
  int step_l, step_r;
  volatile double turn_f;  // 旋回の強さ(0〜1)。interrupt()が外輪・内輪の速度に反映する
  volatile bool turn_enable;  // trueの間、interrupt()がturn_fで左右速度に差をつける
  int turn_sign;              // +1:左旋回方向、-1:右旋回方向
  volatile bool abort_armed;  // trueの間、interrupt()がスイッチを見る
  int abort_count;            // スイッチが続けて押されている時間[ms]
  void dirSet(t_CW_CCW dir_left, t_CW_CCW dir_right);
  void speedSet(double l_speed, double r_speed);
  void stepGet(void);
  void stepGetLR(void);
  void stay(float l_speed);
  void stop(void);
  void moveFixed(t_CW_CCW dir, int len, int spd);
  double slalomRampAngle(double s_end);  // fを上げる区間で外輪が0→s_end[mm]走る間の旋回角[rad]
  double slalomLength(double obj_th);  // obj_th[rad]曲がるスラロームの外輪の走行距離[mm]
};

extern RUN g_run;

void controlInterrupt(void);

#endif /* SRC_RUN_H_ */
