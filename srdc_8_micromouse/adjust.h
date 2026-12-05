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

#ifndef SRC_ADJUST_H_
#define SRC_ADJUST_H_

#include "map_manager.h"  // t_local_direction

// 調整モードは1〜11、ADJUST_MODE_EXITで走行モードの選択へ戻る。「次」で1つ進め、ADJUST_MODE_EXITの次は1
#define ADJUST_MODE_EXIT 12

class ADJUST
{
public:
  void menu(void);
  void modeListPrint(void);  // 調整モード一覧をシリアルへ出力
  void adcView(void);
  void straightCheck(int section_check);
  void straightToWallCheck(void);
  void rotationCheck(void);
  void circuitCheck(void);
  void slalomSequenceCheck(void);
  void straightSensorDiag(float section_check);
  void slalomTurnCheck(t_local_direction dir);
  void frontThresholdCalib(void);
  void mapView(void);  // Flashに保存した迷路をシリアルへ表示
  // g_mapの壁情報をシリアルへ表示する。cellがnullptrでなければ、区画(x,y)の中にcell(x,y)の2文字を出す
  void mapDraw(const char * (*cell)(int x, int y) = nullptr);
  unsigned char modeExec(unsigned char _mode);
};

extern ADJUST g_adjust;

#endif /* SRC_ADJUST_H_ */