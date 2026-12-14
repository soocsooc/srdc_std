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

// oneStepDynamic()(run_dynamic.cpp)で区画境界への到達を判定する探索走行(設計メモ §4)

#include "pico_common.h"

// 区画中心で180度回転する。前壁と左壁があればuTurn(right)、前壁と右壁があればuTurn(left)で壁に当てて
// 位置を補正し、どちらでもなければその場でrotate(right, 2)する(設計メモ §5)
void SEARCH::turnBack(bool wall_f, bool wall_r, bool wall_l)
{
  if (wall_f && wall_l) {
    g_run.uTurn(right);
  } else if (wall_f && wall_r) {
    g_run.uTurn(left);
  } else {
    g_run.rotate(right, 2);
  }
}

// 足立法で壁情報を更新しながらゴールまで探索する。前進はoneStepDynamic()で、前センサの値から
// 区画境界への到達を判定する。right/leftはrotate()で回る
void SEARCH::adachiDynamic(char gx, char gy, char gx2, char gy2)
{
  t_global_direction glob_nextdir;
  int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる巡航速度

  // 現在位置から最初の進行方向へ向きを合わせる
  switch (g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir)) {
    case front:
      break;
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
      // 壁情報の誤りなどでゴールへ行けないと判定した。motorDisable()はnextDirGet()の中で実行済み
      // (設計メモ §8)
      return;
  }

  // 後ろ壁に合わせるのはスタート区画から出るときだけ(復路の開始は後ろに壁がない)
  g_run.startAccelerate(SECTION / 3, cruise_speed, (g_map.mypos.x == 0) && (g_map.mypos.y == 0));
  // 助走はSECTION/3なので、残りを等速で進んで区画境界に着いてから壁を読む(設計メモ §4)
  g_run.oneStep(HALF_SECTION - SECTION / 3, cruise_speed);

  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // センサで壁情報を更新し、次の方向へ進む
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
    ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);

    switch (g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir)) {
      case front:
        // 区画境界から走るので、壁切れ補正には0を渡す(設計メモ §17)。前壁は354mm以上先なので、
        // 走り始めてすぐ前センサの値がしきい値を超えても区画境界とみなさない(設計メモ §18)
        g_run.oneStepDynamic(
          SECTION, cruise_speed, g_sensor.th_approach, false, 0, 0, SECTION - DYNAMIC_EARLY_MAX);
        break;
      case right:
        g_run.decelerate(HALF_SECTION, cruise_speed);
        g_run.rotate(right, 1);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case left:
        g_run.decelerate(HALF_SECTION, cruise_speed);
        g_run.rotate(left, 1);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case rear:
        g_run.decelerate(HALF_SECTION, cruise_speed);
        g_run.rotate(right, 2);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case loca_dir_error:
        // motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)
        return;
    }

    g_map.mypos.dir = glob_nextdir;  //方向を更新
    g_map.axisUpdate();
  }

  g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
  ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
  g_run.decelerate(HALF_SECTION, cruise_speed);
}

// adachiDynamic()の90度旋回を、区画境界からのslalomCell()に置き換えた版(止まらずに曲がる)。
// 後ろへはturnBack()で回る(設計メモ §4・§3)
void SEARCH::adachiSlalomDynamic(char gx, char gy, char gx2, char gy2)
{
  t_global_direction glob_nextdir;
  int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる巡航速度

  // 現在位置から最初の進行方向へ向きを合わせる
  switch (g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir)) {
    case front:
      break;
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
      // 壁情報の誤りなどでゴールへ行けないと判定した。motorDisable()はnextDirGet()の中で実行済み
      // (設計メモ §8)
      return;
  }

  // 後ろ壁に合わせるのはスタート区画から出るときだけ(復路の開始は後ろに壁がない)
  g_run.startAccelerate(SECTION / 3, cruise_speed, (g_map.mypos.x == 0) && (g_map.mypos.y == 0));
  // 助走はSECTION/3なので、残りを等速で進んで区画境界に着いてから壁を読む(設計メモ §4)
  g_run.oneStep(HALF_SECTION - SECTION / 3, cruise_speed);

  g_map.mypos.dir = glob_nextdir;
  g_map.axisUpdate();

  // センサで壁情報を更新し、次の方向へ進む
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    // 側方壁はモード3専用のth_wall_slalomで判定する(設計メモ §5)
    const bool is_wall_r = g_sensor.sen_r.value > g_sensor.sen_r.th_wall_slalom;
    const bool is_wall_l = g_sensor.sen_l.value > g_sensor.sen_l.th_wall_slalom;
    g_map.wallSet(g_sensor.sen_f.is_wall, is_wall_r, is_wall_l);
    ledWallShow(is_wall_l, g_sensor.sen_f.is_wall, is_wall_r);

    const t_local_direction local_dir = g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir);
    switch (local_dir) {
      case front:
        // 区画境界から走るので、壁切れ補正には0を渡す(設計メモ §17)。走り始めてすぐ前センサの値が
        // しきい値を超えても区画境界とみなさない(設計メモ §18)
        g_run.oneStepDynamic(
          SECTION, cruise_speed, g_sensor.th_approach_slalom, false, DYNAMIC_EXTEND_LEN, 0,
          SECTION - DYNAMIC_EARLY_MAX);
        break;
      case right:
      case left:
        // スラロームが続くと距離だけで境界を決めるので、前壁が見えていてしきい値に届いていなければ
        // しきい値まで進んで位置を合わせてから曲がる(設計メモ §4)
        if (g_sensor.sen_f.is_wall && (g_sensor.sen_f.value <= g_sensor.th_approach_slalom)) {
          g_run.oneStepDynamic(
            0, (int)g_run.speed, g_sensor.th_approach_slalom, false, DYNAMIC_EXTEND_LEN);
        }
        g_run.slalomCell(local_dir);
        break;
      case rear:
        // 当てる壁のある側へ回る(設計メモ §5)
        g_run.decelerate(HALF_SECTION, g_run.speed);
        turnBack(g_sensor.sen_f.is_wall, is_wall_r, is_wall_l);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        break;
      case loca_dir_error:
        // motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)
        return;
    }

    g_map.mypos.dir = glob_nextdir;  //方向を更新
    g_map.axisUpdate();
  }

  const bool goal_wall_r = g_sensor.sen_r.value > g_sensor.sen_r.th_wall_slalom;
  const bool goal_wall_l = g_sensor.sen_l.value > g_sensor.sen_l.th_wall_slalom;
  g_map.wallSet(g_sensor.sen_f.is_wall, goal_wall_r, goal_wall_l);
  ledWallShow(goal_wall_l, g_sensor.sen_f.is_wall, goal_wall_r);
  g_run.decelerate(HALF_SECTION, g_run.speed);
}
