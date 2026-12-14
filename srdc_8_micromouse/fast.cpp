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

FAST g_fast;

// 距離len[mm]を初速v0から最高速vmaxまで加速し、終速v1まで減速して走る時間[us]。a[mm/s^2]。
// run.cppのstraight()/accelerate()/decelerate()と同じ台形の速度変化とみなす(設計メモ §11)
static float trapTime(float len, float v0, float v1, float vmax, float a)
{
  if (len <= 0.0f) return 0.0f;
  v0 = max(v0, (float)MIN_SPEED);
  v1 = max(v1, (float)MIN_SPEED);
  vmax = max(vmax, max(v0, v1));
  const float d_acc = (vmax * vmax - v0 * v0) / (2.0f * a);
  const float d_dec = (vmax * vmax - v1 * v1) / (2.0f * a);
  if (d_acc + d_dec <= len) {
    return ((vmax - v0) / a + (vmax - v1) / a + (len - d_acc - d_dec) / vmax) * 1.0e6f;
  }
  const float vp = sqrtf((2.0f * a * len + v0 * v0 + v1 * v1) / 2.0f);
  if (vp < max(v0, v1)) {
    return len * 2.0f / (v0 + v1) * 1.0e6f;  // v0からv1まで加減速し切れない短い距離。平均速度で近似する
  }
  return ((vp - v0) / a + (vp - v1) / a) * 1.0e6f;
}

// 走行パラメータから経路探索の重み(各動作の時間)を作る。slalom=trueでrunSlalom()用。
// v_maxは直進区間の最高速度[mm/s](設計メモ §11)
static void costMake(bool slalom, short v_max_mm, t_path_cost * c)
{
  const float a = g_run.search_accel * 1000.0f;     // 半区画の加減速(曲がり角・ゴールの前後)
  const float a_fast = g_run.fast_accel * 1000.0f;  // 複数区画の直進
  const float v_stop = (float)g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる速度
  const float v_c = slalom ? (float)g_run.slalom_speed : v_stop;   // 直進区間の始めと終わりの速度
  const float v_max = (float)v_max_mm;
  const float wait = STOP_WAIT_MS * 1000.0f;  // stop()の待ち時間

  // 超信地旋回(rotate())。片輪がtread_width×π/4×times走る間をturn_accelで加減速する
  auto rotTime = [&](int times) {
    return trapTime(
             g_run.tread_width * PI / 4.0f * times, MIN_SPEED, MIN_SPEED, g_run.search_speed,
             g_run.turn_accel * 1000.0f) +
           wait;
  };

  c->straight[0] = 0;
  c->goal[0] = (uint32_t)(trapTime(HALF_SECTION, v_c, MIN_SPEED, v_c, a) + wait);
  for (int k = 1; k < MAZESIZE_MAX; k++) {
    c->straight[k] = (uint32_t)trapTime(k * SECTION, v_c, v_c, v_max, a_fast);
    c->goal[k] = (uint32_t)(trapTime(k * SECTION, v_c, v_stop, v_max, a_fast) +
                            trapTime(HALF_SECTION, v_stop, MIN_SPEED, v_stop, a) + wait);
  }
  if (slalom) {
    // slalomCell()は区画境界から次の区画境界までをほぼslalom_speedで走る
    c->turn = (uint32_t)(SECTION / v_c * 1.0e6f);
  } else {
    // decelerate(HALF) → rotate(90度) → accelerate(HALF)
    c->turn = (uint32_t)(trapTime(HALF_SECTION, v_c, MIN_SPEED, v_c, a) + wait + rotTime(1) +
                         trapTime(HALF_SECTION, MIN_SPEED, v_c, v_c, a));
  }
  c->rotate[0] = 0;
  c->rotate[1] = (uint32_t)rotTime(1);
  c->rotate[2] = (uint32_t)rotTime(2);
}

// 経路を作ってSerialへ出す。ゴールへ行けなければ点滅で知らせてfalse(設計メモ §8・§11)
static bool fastPathPrepare(bool slalom, short v_max, short gx, short gy, short gx2, short gy2)
{
  t_path_cost cost;
  uint32_t total_us;
  costMake(slalom, v_max, &cost);
  if (!g_map.fastPathMake(gx, gy, gx2, gy2, cost, &total_us)) {
    Serial.printf("fast path: goal unreachable\r\n");
    g_map.unreachableWait();
    return false;
  }
  Serial.printf(
    "fast path (%s, max %d mm/s): turn %lu ms, est. %lu ms\r\n", slalom ? "slalom" : "pivot",
    v_max, (unsigned long)(cost.turn / 1000), (unsigned long)(total_us / 1000));
  g_map.fastPathPrint();
  return true;
}

// pathShow()で区画に出す印。-1は経路外、0〜3は区画を出る向き(north〜west)、4はゴール
static signed char path_mark[MAZESIZE_MAX][MAZESIZE_MAX];

static const char * pathCell(int x, int y)
{
  static const char * const text[5] = {
    "\x1b[32m^^", "\x1b[32m>>", "\x1b[32mvv", "\x1b[32m<<", "\x1b[36mGG"};
  const signed char m = path_mark[x][y];
  return (m < 0) ? nullptr : text[m];
}

bool FAST::pathShow(int mode)
{
  bool slalom;
  short v_max;
  switch (mode) {
    case 4:
    case 5:
      slalom = (mode == 5);
      g_run.runSetSelect(RUN_SET_FAST);
      break;
    case 8:
      slalom = true;
      g_run.runSetSelect(RUN_SET_FASTER);
      break;
    default:
      return false;
  }
  v_max = g_run.max_speed;

  // 走行モードと同じく、保存した迷路のスタート区画から北向きで経路を作る
  mapCopy();
  g_map.positionInit();
  t_path_cost cost;
  uint32_t total_us;
  costMake(slalom, v_max, &cost);
  if (!g_map.fastPathMake(
        g_map.goal_mx, g_map.goal_my, g_map.goal_mx2, g_map.goal_my2, cost, &total_us)) {
    Serial.printf("mode %d: goal unreachable\r\n", mode);
    return true;
  }

  memset(path_mark, -1, sizeof(path_mark));
  int x = g_map.mypos.x, y = g_map.mypos.y;
  for (int i = 0; i < g_map.fastPathLen(); i++) {
    const t_global_direction d = g_map.fastPathDir(i);
    path_mark[x][y] = (signed char)d;
    x += (d == east) ? 1 : (d == west) ? -1 : 0;
    y += (d == north) ? 1 : (d == south) ? -1 : 0;
  }
  path_mark[x][y] = 4;

  g_adjust.mapDraw(pathCell);
  Serial.printf(
    "mode %d (%s, max %d mm/s): turn %lu ms, est. %lu ms\r\n", mode, slalom ? "slalom" : "pivot",
    v_max, (unsigned long)(cost.turn / 1000), (unsigned long)(total_us / 1000));
  g_map.fastPathPrint();
  return true;
}

// 既知の迷路情報から走行時間が最小の経路(ダイクストラ法)を作り、直進区間をまとめて走る。最短のセットを使う
void FAST::run(short gx, short gy, short gx2, short gy2)
{
  g_run.runSetSelect(RUN_SET_FAST);
  t_global_direction glob_nextdir;
  int straight_count = 0;
  int turn_speed = g_run.stoppableSpeed(HALF_SECTION);  // 旋回・ゴール前後の速度

  if (!fastPathPrepare(false, g_run.max_speed, gx, gy, gx2, gy2)) return;

  // 次の方向へ向きを合わせる
  switch (g_map.fastPathNext(&glob_nextdir)) {
    case right:
      g_run.rotate(right, 1);
      break;
    case left:
      g_run.rotate(left, 1);
      break;
    case rear:
      g_run.rotate(right, 2);
      break;
    case loca_dir_error:
      // 経路の列が尽きた(通常は起きない)。motorDisable()はfastPathNext()の中で実行済み(設計メモ §8)
      return;
    default:
      break;
  }

  g_run.startAccelerate(HALF_SECTION, turn_speed);
  straight_count = 0;
  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // 曲がり角までの区間をまとめて走行する
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    switch (g_map.fastPathNext(&glob_nextdir)) {
      case front:
        straight_count++;
        break;
      case right:
        if (straight_count > 0) {
          g_run.straight(
            straight_count * SECTION, turn_speed, g_run.max_speed, turn_speed, g_run.fast_accel);
          straight_count = 0;
        }
        ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
        g_run.decelerate(HALF_SECTION, turn_speed, true);
        g_run.rotate(right, 1);
        g_run.accelerate(HALF_SECTION, turn_speed);
        break;
      case left:
        if (straight_count > 0) {
          g_run.straight(
            straight_count * SECTION, turn_speed, g_run.max_speed, turn_speed, g_run.fast_accel);
          straight_count = 0;
        }
        ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
        g_run.decelerate(HALF_SECTION, turn_speed, true);
        g_run.rotate(left, 1);
        g_run.accelerate(HALF_SECTION, turn_speed);
        break;
      case loca_dir_error:
        // motorDisable()はfastPathNext()の中で実行済み(設計メモ §8)
        return;
      default:
        break;
    }
    g_map.mypos.dir = glob_nextdir;
    g_map.axisUpdate();
  }
  if (straight_count > 0) {
    g_run.straight(
      straight_count * SECTION, turn_speed, g_run.max_speed, turn_speed, g_run.fast_accel);
  }
  // 復路の探索が最初の向きを未知の壁で決めないよう、入ったゴール区画の壁を記録する(設計メモ §11)
  g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
  ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
  g_run.decelerate(HALF_SECTION, turn_speed, true);
}

// 既知の迷路情報から直進区間をまとめて最短走行(スラローム版)。最短のセットを使う
void FAST::runSlalom(short gx, short gy, short gx2, short gy2)
{
  g_run.runSetSelect(RUN_SET_FAST);
  runSlalomAt(gx, gy, gx2, gy2, g_run.max_speed);
}

// runSlalom()を最速のセットで走るもの。モード8(往路のみ)で使う(設計メモ §11・§12)
void FAST::runSlalomFaster(short gx, short gy, short gx2, short gy2)
{
  g_run.runSetSelect(RUN_SET_FASTER);
  runSlalomAt(gx, gy, gx2, gy2, g_run.max_speed);
}

// スラローム版の最短走行の本体。直進区間はv_max[mm/s]まで加速する。90度旋回はslalomCell()、
// 行き止まりはturnBack()、開始直後の方向合わせのみrotate()。詳細は設計メモ §3参照
void FAST::runSlalomAt(short gx, short gy, short gx2, short gy2, short v_max)
{
  t_global_direction glob_nextdir;
  int straight_count = 0;
  const int stop_speed = g_run.stoppableSpeed(HALF_SECTION);  // ゴール・Uターン前の速度

  if (!fastPathPrepare(true, v_max, gx, gy, gx2, gy2)) return;

  // 次の方向へ向きを合わせる(停止状態のためrotate()を使う)
  switch (g_map.fastPathNext(&glob_nextdir)) {
    case right:
      g_run.rotate(right, 1);
      break;
    case left:
      g_run.rotate(left, 1);
      break;
    case rear:
      g_run.rotate(right, 2);
      break;
    case loca_dir_error:
      // 経路の列が尽きた(通常は起きない)。motorDisable()はfastPathNext()の中で実行済み(設計メモ §8)
      return;
    default:
      break;
  }

  g_run.startAccelerate(HALF_SECTION, g_run.slalom_speed);
  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // 曲がり角までの区間をまとめて走行する
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    const t_local_direction dir = g_map.fastPathNext(&glob_nextdir);
    switch (dir) {
      case front:
        straight_count++;
        break;
      case right:
      case left:
        if (straight_count > 0) {
          g_run.straight(
            straight_count * SECTION, g_run.speed, v_max, g_run.slalom_speed, g_run.fast_accel);
          straight_count = 0;
        }
        // 側壁はゴール区画の記録と同じth_wall_slalomで判定する
        ledWallShow(
          g_sensor.sen_l.value > g_sensor.sen_l.th_wall_slalom, g_sensor.sen_f.is_wall,
          g_sensor.sen_r.value > g_sensor.sen_r.th_wall_slalom);
        // 直進もスラロームも距離だけで区画をつなぐので、前壁が見えていてしきい値に届いていなければ
        // しきい値まで進んで位置を合わせてから曲がる(モード3と同じ、設計メモ §4・§11)
        if (g_sensor.sen_f.is_wall && (g_sensor.sen_f.value <= g_sensor.th_approach_slalom)) {
          g_run.oneStepDynamic(
            0, (int)g_run.speed, g_sensor.th_approach_slalom, false, DYNAMIC_EXTEND_LEN);
        }
        g_run.slalomCell(dir);
        break;
      case rear:
        // 既知の壁だけの経路では通常は起きない(設計メモ §11)
        if (straight_count > 0) {
          g_run.straight(
            straight_count * SECTION, g_run.speed, v_max, stop_speed, g_run.fast_accel);
          straight_count = 0;
        }
        ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
        g_run.decelerate(HALF_SECTION, g_run.speed, true);
        g_search.turnBack(
          g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
        g_run.accelerate(HALF_SECTION, g_run.slalom_speed);
        break;
      case loca_dir_error:
        // motorDisable()はfastPathNext()の中で実行済み(設計メモ §8)
        return;
      default:
        break;
    }
    g_map.mypos.dir = glob_nextdir;
    g_map.axisUpdate();
  }
  if (straight_count > 0) {
    g_run.straight(
      straight_count * SECTION, g_run.speed, v_max, stop_speed, g_run.fast_accel);
  }
  // ゴール区画の壁を記録する(run()と同じ、設計メモ §11)。側壁は復路のモード3と同じth_wall_slalomで判定
  const bool goal_wall_r = g_sensor.sen_r.value > g_sensor.sen_r.th_wall_slalom;
  const bool goal_wall_l = g_sensor.sen_l.value > g_sensor.sen_l.th_wall_slalom;
  g_map.wallSet(g_sensor.sen_f.is_wall, goal_wall_r, goal_wall_l);
  ledWallShow(goal_wall_l, g_sensor.sen_f.is_wall, goal_wall_r);
  g_run.decelerate(HALF_SECTION, g_run.speed, true);
}
