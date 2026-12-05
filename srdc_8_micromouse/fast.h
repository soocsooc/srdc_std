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

#ifndef SRC_FAST_H_
#define SRC_FAST_H_

class FAST
{
public:
  void run(short gx, short gy, short gx2, short gy2);
  void runSlalom(short gx, short gy, short gx2, short gy2);
  void runSlalomFaster(short gx, short gy, short gx2, short gy2);
  // 走行モードmode(4・5・8)が走る経路を、Flashに保存した迷路の上にシリアルで表示する。
  // モータは動かさない。modeが最短走行のモードでなければfalse
  bool pathShow(int mode);

private:
  void runSlalomAt(short gx, short gy, short gx2, short gy2, short v_max);
};

extern FAST g_fast;

#endif /* SRC_FAST_H_ */
