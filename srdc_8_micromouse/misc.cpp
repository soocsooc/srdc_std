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

MISC g_misc;

// 到達不能でスイッチを押して抜けたか、走行中にスイッチで強制終了したらtrue。modeExec()は往路・復路の
// 各呼び出しの後でこれを見て、残りの処理をせずに終える(設計メモ §8)
static bool modeStopped(void) { return g_map.unreachable || g_run.aborted; }

// 走行ログを記録するモードか。調整メニューの中は、ADJUST::menu()が調整モードごとに記録する(設計メモ §16)
static bool modeLogged(int mode)
{
  return (mode != MODE_ERASE_MAP) && (mode != MODE_ADJUST) && (mode != MODE_LOG);
}

// 走行中のスイッチで強制終了できるモードか。モード1は区画境界でスイッチを見て止まり、
// 迷路情報を保存するので対象にしない(設計メモ §8)
static bool modeAbortable(int mode) { return ((mode >= 2) && (mode <= 5)) || (mode == 8); }

// 区画中心でその場で180度回り、向きを記録する
static void turnAroundInPlace(void)
{
  g_run.rotate(right, 2);
  g_map.nextDir(right);
  g_map.nextDir(right);
}

// 往路を終えた後の共通処理。ゴールで向きを変えて知らせ、search_returnの探索でスタートへ戻り、
// 地図を保存する。往路が到達不能か強制終了なら何もしない(設計メモ §8)。
// fast_returnがtrueなら、最短走行の往路で切り替えたセットを探索のセットへ戻してから戻る(設計メモ §12)
static void returnToStart(void (SEARCH::*search_return)(char, char, char, char), bool fast_return)
{
  if (modeStopped()) return;
  g_map.goalArriveSet();  // 復路でゴール区画の歩数をそろえる(設計メモ §9)
  turnAroundInPlace();
  g_misc.goalAppeal();
  if (fast_return) g_run.runSetSelect(RUN_SET_SEARCH);
  (g_search.*search_return)(0, 0, 0, 0);  // スタートに戻る
  if (modeStopped()) return;
  turnAroundInPlace();
  mapWrite();
}

// スイッチで強制終了したことを低い音で知らせ、スイッチが離されるのを待つ(待たないとloop()が
// 次の操作として読む)。途中まで書いた壁情報は使わず、Flashに保存してある迷路へ戻す(設計メモ §8)
static void abortFinish(void)
{
  buzzerEnable(DEC_FREQ);
  delay(300);
  buzzerDisable();
  switchGet();
  mapCopy();
}

// ボタン入力値を増加させ、上限を越えたら先頭へ戻す
short MISC::buttonInc(short data, short limit, short limit_data)
{
  data++;
  if (data > limit) {
    data = limit_data;
  }
  buzzerEnable(INC_FREQ);
  delay(30);
  buzzerDisable();
  return data;
}

// 決定ボタンの確認音を鳴らす
void MISC::buttonOk(void)
{
  buzzerEnable(DEC_FREQ);
  delay(80);
  buzzerEnable(INC_FREQ);
  delay(80);
  buzzerDisable();
}

// ゴール到達をLEDで通知し、探索した地図を保存
void MISC::goalAppeal(void)
{
  unsigned char led_data;

  int wtime = 100;

  motorDisable();
  mapWrite();

  for (int j = 0; j < 6; j++) {
    led_data = 1;
    for (int i = 0; i < 4; i++) {
      ledSet(led_data);
      led_data <<= 1;
      delay(wtime);
    }
    led_data = 8;
    for (int i = 0; i < 4; i++) {
      ledSet(led_data);
      led_data >>= 1;
      delay(wtime);
    }
    wtime -= 5;
  }

  delay(100);
  motorEnable();
}

// 走行モードの一覧をシリアルへ出力する(USBシリアルのlist_r)。modeExec()のcaseと対応させること
void MISC::modeListPrint(void)
{
  static const char * const names[] = {
    "1: lefthand (get wall)",
    "2: adachi search",
    "3: adachi search slalom",
    "4: fast run",
    "5: fast run slalom",
    "6: erase map",
    "7: adjust menu",
    "8: fast run slalom (faster, one way)",
    "9: log output (serial)",
  };
  for (const char * n : names) Serial.println(n);
}

// 選択された走行・調整モードを実行
void MISC::modeExec(int mode)
{
  // 実行するモードを選択状態として記録する(全モード共通、設計メモ §13参照)
  mode_select = mode;
  // 走行中はWebからの保存を断る。調整メニューは中でWebを使うので除く(設計メモ §12)
  g_mode_running = (mode != MODE_ADJUST);
  g_map.unreachable = false;
  // 探索のセットで始める。最短走行の往路は、FASTの各関数の中で最短・最速のセットに切り替える(設計メモ §12)
  g_run.runSetSelect(RUN_SET_SEARCH);
  motorEnable();
  delay(500);
  // 走るモードだけ走行ログを記録する
  if (modeLogged(mode)) logStart(mode);
  // モード2〜5・8は、走行中にスイッチを押すとその場で止めて終える(設計メモ §8)
  if (modeAbortable(mode)) g_run.abortArm();

  const short gx = g_map.goal_mx, gy = g_map.goal_my, gx2 = g_map.goal_mx2, gy2 = g_map.goal_my2;
  switch (mode) {
    case 1:  //迷路情報を取得する左手法
      g_map.positionInit();
      g_search.lefthandGetWall(gx, gy, gx2, gy2);
      mapWrite();
      break;
    case 2:  //足立法(前壁で区画境界を判定)
      g_map.positionInit();
      g_search.adachiDynamic(gx, gy, gx2, gy2);  // ゴールへ向かう
      returnToStart(&SEARCH::adachiDynamic, false);
      break;
    case 3:  //足立法(前壁で区画境界を判定、スラローム版)
      g_map.positionInit();
      g_search.adachiSlalomDynamic(gx, gy, gx2, gy2);  // ゴールへ向かう
      returnToStart(&SEARCH::adachiSlalomDynamic, false);
      break;
    case 4:  //最短走行
      mapCopy();
      g_map.positionInit();
      g_fast.run(gx, gy, gx2, gy2);
      returnToStart(&SEARCH::adachiDynamic, true);  // 復路はモード2の探索で戻る(設計メモ §11)
      break;
    case 5:  //最短走行(スラローム版)
      mapCopy();
      g_map.positionInit();
      g_fast.runSlalom(gx, gy, gx2, gy2);
      returnToStart(&SEARCH::adachiSlalomDynamic, true);  // 復路はモード3の探索で戻る(設計メモ §11)
      break;
    case MODE_ERASE_MAP:  //Flash上のマップ情報を消去
      mapErase();
      g_misc.buttonOk();  //完了を音で通知
      break;
    case MODE_ADJUST:
      motorDisable();
      g_adjust.menu();  //調整メニューに行く
      break;
    case 8:  //最短走行(スラローム版、直進を速くして往路のみ)
      mapCopy();
      g_map.positionInit();
      g_fast.runSlalomFaster(gx, gy, gx2, gy2);
      if (modeStopped()) break;  // 到達不能でスイッチを押して抜けたか、強制終了したら中断(設計メモ §8)
      turnAroundInPlace();
      g_misc.goalAppeal();
      break;
    case MODE_LOG:  //走行ログをシリアルへ出力
      motorDisable();
      logPrint();
      g_misc.buttonOk();  //完了を音で通知
      break;
    default:
      break;
  }

  ledSet(mode);  // 走行中のLED表示を、実行したモード番号の表示へ戻す(設計メモ §13)
  motorDisable();
  if (g_run.aborted) abortFinish();
  g_run.abortClear();
  logStop();  // 走行ログをFlashへ保存する(設計メモ §16)
  g_mode_running = false;
}
