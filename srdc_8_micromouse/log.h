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

// 走行ログ(設計メモ §16)。走行中は制御割り込みからRAMへ記録し、モードの終わりにFlashへ保存する。
// 走行モード9かUSBシリアルのlogコマンドでCSVにして出力する

#ifndef SRC_LOG_H_
#define SRC_LOG_H_

// logStart()に渡すモード番号。走行モードはそのまま、調整モードはこの値を足す
#define LOG_MODE_ADJUST 100

// 記録用のメモリを確保する(setup()で1回)。確保できた件数と空きヒープをシリアルに出す
void logInit(void);
void logStart(int mode);  // 記録を消して、記録を始める
void logStop(void);  // 記録を止め、1件以上あれば/log.binへ保存する(モータを止めてから呼ぶ)
// 1kHzの制御割り込み(RUN::interrupt())から呼ぶ。モータが動いている間だけ、LOG_PERIOD_MSごとに1件記録する
// wall_errは壁制御の誤差(con_wall.error)、turn_fはスラロームの旋回の強さ(0〜1)。壁制御・旋回をしていないときは0を記録する
void logSample(
  double speed, double speed_l, double speed_r, bool wall_ctrl, bool turn, double wall_err,
  double turn_f);
void logPrint(void);  // 記録(RAMになければ/log.bin)をCSVでシリアルへ出力する

#endif /* SRC_LOG_H_ */
