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

bool SEARCH::faceDir(t_local_direction dir)
{
  switch (dir) {
    case front:
      return true;
    case right:
    case left:
      g_run.rotate(dir, 1);
      return true;
    case rear:
      g_run.rotate(right, 2);
      return true;
    default:
      return false;
  }
}

void SEARCH::slalomSideWallGet(bool * wall_r, bool * wall_l)
{
  *wall_r = g_sensor.sen_r.value > g_sensor.sen_r.th_wall_slalom;
  *wall_l = g_sensor.sen_l.value > g_sensor.sen_l.th_wall_slalom;
}

void SEARCH::slalomFrontAlign(bool after_slalom)
{
  if (g_run.slalom_front_th <= 0) return;
  // 旋回の直後は前センサの値が平滑化で遅れて小さく出るので、しきい値に届かず延長の上限まで進んでしまう(設計メモ §4)
  if (after_slalom) return;
  // セットごとのベース値にsen_ratioを掛ける。速いセットほどセンサの遅れで値が小さく出るので、低い値にしてある
  const int th = (int)(((long)g_run.slalom_front_th * g_sensor.ratio_pct + 50) / 100);
  if (g_sensor.sen_f.is_wall && (g_sensor.sen_f.value <= th)) {
    g_run.oneStepDynamic(0, (int)g_run.speed, th, false, DYNAMIC_EXTEND_LEN);
  }
}

// 向きをglob_dirへ更新し、その向きの隣の区画へ入ったとして現在位置を進める
static void cellEnter(t_global_direction glob_dir)
{
  g_map.mypos.dir = glob_dir;
  g_map.axisUpdate();
}

// 探索の走り出し。区画中心で止まった状態から最初の進行方向へ向きを合わせ、次の区画境界まで進む。
// ゴールへ行けないと判定したらfalse。motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)
static bool searchStart(char gx, char gy, char gx2, char gy2, int cruise_speed)
{
  t_global_direction glob_nextdir;
  if (!g_search.faceDir(g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir))) return false;

  // 後ろ壁に合わせるのはスタート区画から出るときだけ(復路の開始は後ろに壁がない)
  g_run.startAccelerate(SECTION / 3, cruise_speed, (g_map.mypos.x == 0) && (g_map.mypos.y == 0));
  // 助走はSECTION/3なので、残りを等速で進んで区画境界に着いてから壁を読む(設計メモ §4)
  g_run.oneStep(HALF_SECTION - SECTION / 3, cruise_speed);

  cellEnter(glob_nextdir);
  return true;
}

// 足立法で壁情報を更新しながらゴールまで探索する。前進はoneStepDynamic()で、前センサの値から
// 区画境界への到達を判定する。right/leftはrotate()で回る
void SEARCH::adachiDynamic(char gx, char gy, char gx2, char gy2)
{
  t_global_direction glob_nextdir;
  const int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる速度

  if (!searchStart(gx, gy, gx2, gy2, cruise_speed)) return;

  // センサで壁情報を更新し、次の方向へ進む
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    // 記録と、前壁を見落としたときの記録し直しに同じ値を使うよう、ここで1回だけ読む
    const bool wall_f = g_sensor.sen_f.is_wall;
    const bool wall_r = g_sensor.sen_r.is_wall;
    const bool wall_l = g_sensor.sen_l.is_wall;
    g_map.wallSet(wall_f, wall_r, wall_l);
    ledWallShow(wall_l, wall_f, wall_r);

    const t_local_direction local_dir = g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir);
    if (local_dir == loca_dir_error)
      return;  // motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)

    if (local_dir != front) {
      // 区画中心で止まって向きを変え、次の区画境界まで進む
      g_run.decelerate(HALF_SECTION, cruise_speed, true);
      faceDir(local_dir);
      g_run.accelerate(HALF_SECTION, cruise_speed);
    } else if (straightGuarded(cruise_speed, g_sensor.th_approach)) {
      // 前半で前壁の見落としを調べ、後半は前センサで区画境界を判定する(設計メモ §15・§18)。
      // 見落としていたら区画中心で止まっているので、前壁を記録し直して向きを選び直す
      g_map.wallSet(true, wall_r, wall_l);
      ledWallShow(wall_l, true, wall_r);
      const t_local_direction retry_dir = g_map.nextDirGet(gx, gy, gx2, gy2, &glob_nextdir);
      switch (retry_dir) {
        case right:
        case left:
          g_run.rotate(retry_dir, 1);
          break;
        case rear:
          turnBack(true, wall_r, wall_l);  // 前壁に当てて位置を補正できる
          break;
        case front:  // 前壁を記録したので選ばれない
        case loca_dir_error:
          // motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)
          return;
      }
      g_run.accelerate(HALF_SECTION, cruise_speed);
    }

    cellEnter(glob_nextdir);
  }

  g_map.wallSet(g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall, g_sensor.sen_l.is_wall);
  ledWallShow(g_sensor.sen_l.is_wall, g_sensor.sen_f.is_wall, g_sensor.sen_r.is_wall);
  g_run.decelerate(HALF_SECTION, cruise_speed, true);
}

// adachiDynamic()の90度旋回を、区画境界からのslalomCell()に置き換えた版(止まらずに曲がる)。
// 後ろへはturnBack()で回る(設計メモ §4・§3)
void SEARCH::adachiSlalomDynamic(char gx, char gy, char gx2, char gy2)
{
  t_global_direction glob_nextdir;
  const int cruise_speed = g_run.stoppableSpeed(HALF_SECTION);  // 半区画で止まり切れる速度

  if (!searchStart(gx, gy, gx2, gy2, cruise_speed)) return;
  bool after_slalom = false;  // 前の動作がスラロームならtrue

  // センサで壁情報を更新し、次の方向へ進む
  while (!g_map.posIn(gx, gy, gx2, gy2)) {
    if (g_run.aborted) return;  // スイッチで強制終了した(設計メモ §8)
    // 側方壁はモード3専用のth_wall_slalomで判定する(設計メモ §5)
    bool is_wall_r, is_wall_l;
    slalomSideWallGet(&is_wall_r, &is_wall_l);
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
        after_slalom = false;
        break;
      case right:
      case left:
        // スラロームが続くと距離だけで境界を決めるので、前壁の手前で位置を合わせてから曲がる(設計メモ §4)
        slalomFrontAlign(after_slalom);
        g_run.slalomCell(local_dir);
        after_slalom = true;
        break;
      case rear:
        // 当てる壁のある側へ回る(設計メモ §5)
        g_run.decelerate(HALF_SECTION, g_run.speed, true);
        turnBack(g_sensor.sen_f.is_wall, is_wall_r, is_wall_l);
        g_run.accelerate(HALF_SECTION, cruise_speed);
        after_slalom = false;
        break;
      case loca_dir_error:
        // motorDisable()はnextDirGet()の中で実行済み(設計メモ §8)
        return;
    }

    cellEnter(glob_nextdir);
  }

  bool goal_wall_r, goal_wall_l;
  slalomSideWallGet(&goal_wall_r, &goal_wall_l);
  g_map.wallSet(g_sensor.sen_f.is_wall, goal_wall_r, goal_wall_l);
  ledWallShow(goal_wall_l, g_sensor.sen_f.is_wall, goal_wall_r);
  g_run.decelerate(HALF_SECTION, g_run.speed, true);
}
