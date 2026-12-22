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
#ifndef PARAMETER_H_
#define PARAMETER_H_

// 各パラメータの初期値と定数。変える場面で次の3つに分けて並べる
//   1. 走行環境(会場・迷路)に合わせて必ず変えるもの
//   2. 挙動の調整のために変えるもの
//   3. 基本的に変えないもの
// 1と2の*_INITはWeb UIとシリアルのsetで変えられ、保存した/parameters.txtの値が優先される。
// ここの値を使うのは、保存値にそのキーがないときと、パラメータを初期化したときだけ(設計メモ §12)

// 手元だけの設定。同じフォルダにparameter_local.h(gitの管理外)があれば先に読み、そこで#defineした
// 迷路の大きさとゴール(下の6つ)とUSE_WEBを、ここの値より優先する(STEP8_GUIDE.md §9)
#if __has_include("parameter_local.h")
#include "parameter_local.h"
#endif

// Web調整(調整モード1)を使うなら1。0ならwebserver.cppの中身と、WiFi・AsyncTCP・ESPAsyncWebServerの
// ライブラリをビルドに入れない
#ifndef USE_WEB
#define USE_WEB 0
#endif

// ======== 1. 走行環境に合わせて必ず変えるもの ========

// ---- 迷路 ----
// ここには競技の規定(16×16区画、ゴールは中央の4区画)を書く。練習用の迷路はparameter_local.hで変える

// 迷路の大きさ[区画]。Web UIで2〜MAZESIZE_MAXの範囲で変更できる(設計メモ §9)
#ifndef MAZESIZE_X_INIT
#define MAZESIZE_X_INIT 16
#endif
#ifndef MAZESIZE_Y_INIT
#define MAZESIZE_Y_INIT 16
#endif

// ゴール区画。(GOAL_X,GOAL_Y)と(GOAL_X2,GOAL_Y2)を対角とする長方形(設計メモ §9)
#ifndef GOAL_X_INIT
#define GOAL_X_INIT 7
#endif
#ifndef GOAL_Y_INIT
#define GOAL_Y_INIT 7
#endif
#ifndef GOAL_X2_INIT
#define GOAL_X2_INIT 8
#endif
#ifndef GOAL_Y2_INIT
#define GOAL_Y2_INIT 8
#endif

// ---- 壁センサ ----
// 下の基準値・閾値には判定時にSEN_RATIOの倍率を掛ける

// 基準値・閾値に掛ける倍率[%]。会場でセンサの感度が変わったときに一括で合わせる(設計メモ §12)
#define SEN_RATIO_INIT 100

// 区画境界(機体の中心を境界線に合わせる)で測った前センサ値。次の区画の奥の壁(174mm先)あり/なし(設計メモ §7)。
// 実機の調整モード10で測った値
#define SEN_F_WALL_INIT 421
#define SEN_F_NOWALL_INIT 18

// 機体が左右の中央にあるときの横センサ値。壁制御の目標値。区画中心では光が柱に当たるので、
// 調整モード10は区画境界に置いて測る(設計メモ §7・§14)
#define REF_SEN_R_INIT 510
#define REF_SEN_L_INIT 564

// 壁があると判断する閾値。調整モード10で測ると、遠い壁(反対側の壁に寄せたとき)と壁なしの値の平均で上書きされる
#define TH_SEN_R_INIT 157
#define TH_SEN_L_INIT 153
// 前センサは区画境界で判定する。上のSEN_F_WALL/NOWALL_INIT(境界で前壁421、2区画先の壁だけなら18)の相乗平均。
// 壁なしの値は壁ありの1/16(26)を下限にするので、√(421×26)≒105。調整モード10で測ると上書きされる(設計メモ §7)
#define TH_SEN_F_INIT 105

// 走行中に前壁が近づいたと判断する前センサの閾値(設計メモ §4)
// モード2用とモード3用。速度が違うため別の値にしてある
// 調整モード10で測ると、壁ありの値にFRONT_APPROACH_PML/FRONT_APPROACH_SLALOM_PMLを掛けた値で上書きされる。
// 下の値は実機で合わせた値で、調整モード8のログ(400mm/s、区画境界の通過時に約449)では区画境界の約17mm・3mm手前に当たる
#define TH_SEN_F_APPROACH_INIT 352
#define TH_SEN_F_APPROACH_SLALOM_INIT 430

// 調整モード10で、区画境界での前壁ありの値(sen_f_wall)に掛けて前センサのしきい値を作る比率[‰](設計メモ §7)。
// どれも実機で合わせた値(sen_f_wallが421のときの到達しきい値352・430、front_stop_th 750、slalom_front_thの最短368)と、
// sen_f_wallが376のときに合わせたslalom_front_thの探索340・最速300を、sen_f_wallとの比にしたもの。センサの感度が変わっても値は比例して変わるとみなす。
// front_stop_thとslalom_front_thは、0(使わない)にしてあれば0のままにする
#define FRONT_APPROACH_PML 836          // th_sen_f_approach(モード2)
#define FRONT_APPROACH_SLALOM_PML 1021  // th_sen_f_approach_slalom(モード3の1区画の直進)
#define FRONT_STOP_TH_PML 1781          // front_stop_th
#define SLALOM_FRONT_TH_PML 904         // slalom_front_th(探索)
#define SLALOM_FRONT_TH_FAST_PML 874    // slalom_front_th_fast(最短)
#define SLALOM_FRONT_TH_FASTER_PML 798  // slalom_front_th_faster(最速)

// モード3の横壁の閾値(th_sen_r/l_slalom)の初期値はTH_SEN_R/L_INITと同じ(設計メモ §5)

// ======== 2. 挙動の調整のために変えるもの ========

// ---- 機体の校正 ----
// タイヤ径・トレッド幅は調整メニュー(モード7)とWeb調整で校正

#define TIRE_DIAMETER_INIT (51.66)  // タイヤ径[mm]、直進距離に影響
#define TREAD_WIDTH_INIT (101)      // トレッド幅[mm]、旋回角度に影響

// スラロームの旋回角の計算に使うトレッド幅[mm]。0ならTREAD_WIDTHと同じ値を使う。曲がりながら走るときの
// 実際のトレッド幅は超信地旋回のときと違うことがあるので別に持つ。旋回の終わりで曲がりすぎるなら小さくする(設計メモ §3)
#define SLALOM_TREAD_WIDTH_INIT 97

#define CON_WALL_KP_INIT 0.5  // 壁制御の比例ゲイン
// 壁制御の微分ゲイン。kd / kp は「何mm先の誤差を見越して補正するか」にあたる(STEP8_GUIDE.md §6)。
// 0ならP制御と同じ。シミュレータ(gui_sim)では、15以上で蛇行が増えた
#define CON_WALL_KD_INIT 1.0
#define CON_WALL_D_WINDOW_MS 60  // D項で誤差の差をとる間隔[ms]
#define CON_WALL_D_HOLD_MM 20  // 制御に使う壁が変わってからD項を止めておく距離[mm]
// accelerate()で走り出してから、片壁の壁制御で壁から離れる向きの補正だけを使う距離[mm](設計メモ §18)。
// 区画中心では横センサが前方の柱を、横が開いていると隣の区画の前方の壁を読み、実機のログでは約30mmまで続いた。
// 0なら制限しない
#define ACCEL_WALL_HOLD_INIT 40

// ---- 速さと加減速 ----

// 探索のセットの値。最短・最速のセットは下の「最短・最速のセット」(設計メモ §12)
#define SEARCH_SPEED_INIT 400       // 探索の速度[mm/s]
#define MAX_SPEED_INIT 1000         // 最短走行の最高速度[mm/s]
#define MAX_SPEED_FASTER_INIT 1300  // モード8の最短走行の最高速度[mm/s]
#define SEARCH_ACCEL_INIT 1.0       // 半区画の加減速度[m/s^2]
#define FAST_ACCEL_INIT 2.5         // 最短走行の直進区間の加速度[m/s^2]
#define TURN_ACCEL_INIT 1.5         // 超信地旋回の加速度[m/s^2]
// stop()で機体が止まるまで待つ時間[ms]。超信地旋回の前後などで止まるたびに待つ。短すぎると揺れが残ったまま
// 次の動作を始め、向きがずれることがある
#define STOP_WAIT_MS_INIT 200

// ---- スラローム ----

// スラロームの旋回中の速度[mm/s](外輪の基準)。旋回の軌跡は速度によらない(設計メモ §3)
#define SLALOM_SPEED_INIT 550

// スラロームの旋回の形(設計メモ §3)
// 外輪 = 速度×(1 + OUTER_GAIN×f)、内輪 = 速度×(1 − (1 − INNER_RATIO)×f)
// fは旋回の強さ。外輪がRAMP_LEN[mm]走る間にfを0→1へ上げ、旋回の終わりに同じ距離で1→0へ下げる
// 下の値(SLALOM_TREAD_WIDTH_INITの97mm)では、一定区間の旋回半径は約66mm、張り出しは約80mm(設計メモ §3)
#define SLALOM_INNER_RATIO_INIT 0.2
#define SLALOM_OUTER_GAIN_INIT 0.3
#define SLALOM_RAMP_LEN_INIT 30.0

// slalomCell()の旋回前の直進に足す距離[mm]。正にすると曲がり始める位置が前へ出る。旋回が区画境界より
// 手前で始まり、内側に寄るとき正にする。0なら旋回前の直進はHALF_SECTION − slalom_offset(設計メモ §3)
#define SLALOM_ENTRY_EXTRA_INIT 0

// slalomCell()の旋回後の直進に足す距離[mm]。0なら旋回後の直進はHALF_SECTION − slalom_offset(設計メモ §3)。
// 負にすると次の旋回が早く始まる。実機のモード3では、旋回が続くと前壁のない曲がり角で外へ膨らみ、-3でほぼ中心を通った
#define SLALOM_EXIT_EXTRA_INIT -3

// スラロームの前の直進で、減速を区画境界のこの距離[mm]手前で終え、残りをslalom_speedの等速で走る。
// 速い直進から減速した直後に曲がると、減速の慣性が残ったまま旋回に入るため(設計メモ §3)。0なら区画境界で減速を終える
#define SLALOM_SETTLE_LEN_INIT 0

// スラロームの前に、前壁が見えていて前センサの値がこのしきい値(ベース値。sen_ratioを掛けて使う)に届いていなければ、
// 届くまで進んでから曲がる(slalomFrontAlign()、設計メモ §4・§11)。前センサの値は平滑化で遅れて出るので、
// 速いセットほど低い値が合う。実機では、探索(モード3、400mm/s)はsen_f_wallが376のとき340、
// 最短(モード5、600mm/s)はsen_f_wallが421のとき368で、旋回の出口でほぼ中心を通った。調整モード10で前壁ありの値から決まる(SLALOM_FRONT_TH_PMLなど)。0なら位置を合わせない
#define SLALOM_FRONT_TH_INIT 381

// ---- 最短・最速のセット ----

// 最短(モード4・5の往路)と最速(モード8)で使う半区画の加減速度とスラロームの値(設計メモ §12)。
// 半区画の加減速度と、ここで書いていないスラロームの値は探索のセットと同じ。直進区間の最高速度はMAX_SPEED_INIT・
// MAX_SPEED_FASTER_INIT、最短の直進区間の加速度はFAST_ACCEL_INIT
// 最短。張り出しは約83mm
#define SEARCH_ACCEL_FAST_INIT SEARCH_ACCEL_INIT
#define SLALOM_SPEED_FAST_INIT 600
#define SLALOM_INNER_RATIO_FAST_INIT 0.26
#define SLALOM_OUTER_GAIN_FAST_INIT 0.45
#define SLALOM_RAMP_LEN_FAST_INIT SLALOM_RAMP_LEN_INIT
#define SLALOM_TREAD_WIDTH_FAST_INIT 97
#define SLALOM_ENTRY_EXTRA_FAST_INIT SLALOM_ENTRY_EXTRA_INIT
#define SLALOM_EXIT_EXTRA_FAST_INIT 0
#define SLALOM_SETTLE_LEN_FAST_INIT SLALOM_SETTLE_LEN_INIT
#define SLALOM_FRONT_TH_FAST_INIT 368
// 最速。旋回の速度と旋回後の直進のほかは最短と同じ値。実機のモード8で、旋回の形を変えずに700mm/sで中心を通った。
// 旋回の速度を上げると連続旋回の終わりで外へ寄ったので、旋回後の直進を2mm短くした(-3では前壁のない曲がり角で内へ寄った)
#define SEARCH_ACCEL_FASTER_INIT SEARCH_ACCEL_FAST_INIT
#define FAST_ACCEL_FASTER_INIT FAST_ACCEL_INIT
#define SLALOM_SPEED_FASTER_INIT 700
#define SLALOM_INNER_RATIO_FASTER_INIT SLALOM_INNER_RATIO_FAST_INIT
#define SLALOM_OUTER_GAIN_FASTER_INIT SLALOM_OUTER_GAIN_FAST_INIT
#define SLALOM_RAMP_LEN_FASTER_INIT SLALOM_RAMP_LEN_FAST_INIT
#define SLALOM_TREAD_WIDTH_FASTER_INIT SLALOM_TREAD_WIDTH_FAST_INIT
#define SLALOM_ENTRY_EXTRA_FASTER_INIT SLALOM_ENTRY_EXTRA_FAST_INIT
#define SLALOM_EXIT_EXTRA_FASTER_INIT -2
#define SLALOM_SETTLE_LEN_FASTER_INIT SLALOM_SETTLE_LEN_FAST_INIT
// 最速の前壁のしきい値は、700mm/sでは最短の値だと最初の旋回で外へ膨らんだので低くした(421×798‰)
#define SLALOM_FRONT_TH_FASTER_INIT 336

// 調整モードで使うセット(0:探索、1:最短、2:最速)
#define ADJUST_SET_INIT 0

// ---- 壁に当てる動作 ----

// 後ろの壁に当てるときのバック距離[mm]。確実に当てるため前進より長くする
// (行き止まりのUターンと走行開始時、設計メモ §6)
#define UTURN_BACK_LEN_INIT 60
// 壁に当てた後、区画中心へ戻る前進距離[mm]
#define WALL_RETURN_LEN_INIT 40
// バックと前進の速度[mm/s]
#define UTURN_SPEED_INIT 100

// ---- 壁切れ補正(設計メモ §17) ----

// 横壁が切れたと判定する位置[mm]。区画境界から測る。0なら、その側では補正しない。
// 調整モード4のログ(edge R/L の pos)で測って決める
#define EDGE_POS_R_INIT 0
#define EDGE_POS_L_INIT 0

// ======== 3. 基本的に変えないもの ========

// ---- ハードウェアと迷路の規定 ----

// モータ1回転あたりのパルス数
// 1.8°モータ、EIC4311(SLA7078互換)はM2=H・M1/M3=Lの2分割なので200×2
#define PULSE_PER_REV 400.0

#define HALF_SECTION 90  // 半区画[mm]
#define SECTION 180      // 1区画[mm]

// ---- 走行の基本動作 ----

#define MIN_SPEED 30  // 最低速度[mm/s]

// 旋回のタイムアウト[ms]。旋回が終わらないときに止める(設計メモ §8)
#define TURN_TIMEOUT_MS 3000

// 走行中にスイッチがこの時間[ms]続けて押されていたら、強制終了する(設計メモ §8)
#define ABORT_HOLD_MS 30

// 走行ログ(設計メモ §16)。記録の間隔[ms]と件数の上限。1件24バイトで、上限を超えたら古い方から上書きする。
// メモリはLOG_CHUNK_RECORDS件(12KB)ずつ、空きヒープがLOG_HEAP_KEEP[バイト]より減らない範囲で確保する。
// 上限まで確保できれば、動いている時間の最後の80秒分(192KB)が残る
#define LOG_PERIOD_MS 10
#define LOG_RECORD_MAX 8000
#define LOG_CHUNK_RECORDS 500
// 確保した後に残す空きヒープ。Webサーバ(USE_WEB)はWi-Fiとサーバの分を多めに残す
#if USE_WEB
#define LOG_HEAP_KEEP 110000
#else
#define LOG_HEAP_KEEP 40000
#endif

// モード1・2で前壁の見落としに気付いたとき、区画中心を越えて減速してよい距離の上限[mm](設計メモ §15)
#define FRONT_GUARD_OVERRUN_MAX 20

// モード3・5・8で、距離では区画境界に着いたが前壁のしきい値に届いていないときに延長する距離の上限[mm]
// (設計メモ §4・§11)
#define DYNAMIC_EXTEND_LEN 15

// モード2・3の1区画の直進で、前センサのしきい値で区画境界とみなしてよい最大の手前の距離[mm](設計メモ §18)。
// 前壁がない区画を直進するので、次の前壁は354mm以上先にある。走り始めてすぐしきい値を超えたら、
// 機体が傾いて横の壁を読んだとみなして使わない
#define DYNAMIC_EARLY_MAX 40

// 前壁で止まる距離を合わせる(設計メモ §19)。減速中に前センサの値がfront_stop_th(ベース値。sen_ratioを掛けて使う)に
// 届いた所を、止まる位置のfront_stop_remain[mm]手前とみなす。値は止まる直前に1190前後で頭打ちになるので、
// 値が単調に増える範囲の値を使う。実機のモード2(探索の速度・加速度1.0)では、750・55で区画中心に止まった。
// front_stop_thは調整モード10で前壁ありの値から決まる(FRONT_STOP_TH_PML)。前センサの向きを変えたら、
// 走行ログで止まる位置を確かめる。front_stop_thが0なら合わせない
#define FRONT_STOP_TH_INIT 750
#define FRONT_STOP_REMAIN_INIT 55
// 合わせる距離の上限[mm]。超えたら読み違いとみなして使わない。回転の後のずれは実機で最大約20mmだった
#define FRONT_STOP_CORR_MAX 25
// 止まる距離を合わせた後の減速度の範囲(search_accelに対する倍率)
#define FRONT_STOP_ACCEL_MIN 0.5
#define FRONT_STOP_ACCEL_MAX 2.0
// 探索と最短走行で止まるとき、止まる位置までの残りがこの距離[mm]を切ったら横の壁制御を止める(設計メモ §19)。
// 横センサは斜め前を向いているので、止まる直前に前壁の角や次の区画の壁を読んで値が上がり、横に壁がなくても
// 壁ありになる。実機のログでは、前壁があってもなくても止まる約35mm手前でしきい値を超え、ない壁へ機体を寄せた
#define FRONT_WALL_CTRL_OFF_LEN 50

// 壁切れ補正(設計メモ §17)。期待する位置とのずれがEDGE_WINDOW[mm]以内のときだけ、ずれのEDGE_GAIN倍だけ
// 位置を直す。壁がEDGE_WALL_MIN_LEN[mm]以上続いてから切れたときだけ壁切れとみなす
#define EDGE_WINDOW 10
#define EDGE_GAIN 0.5f
#define EDGE_WALL_MIN_LEN 20
// 走行関数のedge_originに渡すと、壁切れ補正をしない
#define EDGE_ORIGIN_OFF (-1)

// ---- センサの読み取り ----

// 横センサが柱を読んだときの値の落ち込みの判定(設計メモ §14)。落ち込み中は負の誤差を制御に使わない
// 400mm/sで柱の落ち込みは約16mm(40ms)かけて30〜40下がる。比べる間隔が短いとノイズと区別できない
#define SEN_DROP_LOOKBACK 20  // 何ms前の値と比べるか(400mm/sで8mm手前)
#define SEN_DROP_PCT 3  // 基準値の何%より大きく下がったら落ち込みとみなすか
#define SEN_DIP_MAX_LEN 30  // 落ち込みの最長距離[mm]。柱で値が下がる区間は約16mm
// 横センサが壁ありになってから、負の誤差(壁から遠い向き)を制御に使わない距離[mm](設計メモ §14)。
// 壁が見え始めると値は20〜25mmかけて基準値まで上がり、その途中の値で壁へ引き寄せてしまう。
// 柱を斜めに読んで約40mm壁ありになることもあった
#define SEN_WALL_ONSET_LEN 40

// LED点灯からAD変換までの待ち時間[us]。受光の出力は点灯直後の減衰波形なので、傾きの緩い所で読み、
// 読むタイミングの揺れによる値のばらつきを抑える
#define SLED_SETTLE_US 32

// センサ値の平滑化の係数a。value = (value*a + 新しい値)/(a+1)
#define SEN_IIR_A 3

// LED点灯からAD変換が終わるまでの許容時間[us]。超えた読み取り値は捨てて前回値を使う
// (STEP8_GUIDE.md §7)
#define SLED_WINDOW_MAX_US 200

// 捨てる読み取り値を表す値。analogRead()は0〜4095なので重ならない
#define SENSOR_SAMPLE_BAD 0xFFFF

// ---- スラロームの内部の定数 ----

// fの最小値。0だと旋回が始まらない
#define SLALOM_F_MIN 0.05
// 内輪がMIN_SPEEDを下回るとき、左右の速度に同じ倍率を掛けて上げる。その倍率の上限
#define SLALOM_MIN_SPEED_SCALE_MAX 2.0

// ---- 保存値の範囲チェック ----
// 範囲外なら初期値に戻す(設計メモ §12)

#define SPEED_SANITY_MAX 3000   // 速度の上限[mm/s](下限はMIN_SPEED)
#define ACCEL_SANITY_MAX 100.0  // 加速度の上限[m/s^2]
// タイヤ径・トレッド幅[mm]の範囲。0などが入ると1パルスの距離や旋回角の計算で0で割る
#define TIRE_DIAMETER_SANITY_MIN 20.0f
#define TIRE_DIAMETER_SANITY_MAX 100.0f
#define TREAD_WIDTH_SANITY_MIN 50.0f
#define TREAD_WIDTH_SANITY_MAX 200.0f
// センサの倍率[%]の範囲
#define SEN_RATIO_MIN 10
#define SEN_RATIO_MAX 500
// スラロームの形のパラメータの上限
#define SLALOM_TREAD_WIDTH_MAX 300.0
#define SLALOM_INNER_RATIO_MAX 0.9
#define SLALOM_OUTER_GAIN_MAX 1.0
#define SLALOM_RAMP_LEN_MAX 150.0
#define SLALOM_ENTRY_EXTRA_MIN -20
#define SLALOM_ENTRY_EXTRA_MAX 30
#define SLALOM_EXIT_EXTRA_MIN -20
#define SLALOM_EXIT_EXTRA_MAX 30
#define SLALOM_SETTLE_LEN_MAX HALF_SECTION
#define SLALOM_FRONT_TH_MAX 4095

// ---- 表示・音・電源 ----

// slalomCell(dir, true)で表示する走行の段階(調整モード3・9)。直進は外側2個、スラローム中は内側2個を点ける
#define LED_PHASE_STRAIGHT 0b1001
#define LED_PHASE_SLALOM 0b0110

// ブザーの音程[Hz]
#define INC_FREQ 3000
#define DEC_FREQ 2000

// 電池電圧の下限[mV](LiPo 3セル)。下回ると低電圧のブザーを鳴らす
#define BATT_MIN 10000
// BATT_MINをこの時間[ms]続けて下回ったときだけ鳴らす。WiFi送信で電圧が一瞬下がっても鳴らないようにする
#define BATT_LOW_ALARM_MS 200

#endif  // PARAMETER_H_
