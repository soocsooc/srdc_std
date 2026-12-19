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

#ifndef SRC_SEARCH_H_
#define SRC_SEARCH_H_

class SEARCH
{
public:
  void lefthandGetWall(char gx, char gy, char gx2, char gy2);
  // 足立法。前進にはoneStepDynamic()を使い、前壁が見えたら区画境界とみなす(設計メモ §4)
  void adachiDynamic(char gx, char gy, char gx2, char gy2);
  // adachiDynamic()の旋回をslalomCell()にした版(設計メモ §3)
  void adachiSlalomDynamic(char gx, char gy, char gx2, char gy2);
  // 区画中心で180度回転する。前壁と左右どちらかの壁があればuTurn()、なければrotate()(設計メモ §5)
  void turnBack(bool wall_f, bool wall_r, bool wall_l);
  // モード1・2の直進。前半で前壁の見落としに気付いたら区画中心で止まってtrueを返す(設計メモ §15)。
  // th_secondが0なら後半は距離だけで、0より大きければ前センサの値がth_secondを超えた所で区画境界とみなす
  bool straightGuarded(int speed, int th_second = 0);
  // 区画中心で止まった状態から、dirの向きへrotate()で回る(frontなら回らない)。
  // dirがloca_dir_errorなら何もせずfalse
  bool faceDir(t_local_direction dir);
  // 側方壁をモード3用のth_wall_slalomで判定する(設計メモ §5)
  void slalomSideWallGet(bool * wall_r, bool * wall_l);
  // スラロームの前に、前壁が見えていて前センサの値が今のセットのslalom_front_thに届いていなければ、
  // しきい値まで進んで位置を合わせる。after_slalomがtrue(前の動作がスラローム)なら合わせない(設計メモ §4・§11)
  void slalomFrontAlign(bool after_slalom);
};

extern SEARCH g_search;

#endif /* SRC_SEARCH_H_ */