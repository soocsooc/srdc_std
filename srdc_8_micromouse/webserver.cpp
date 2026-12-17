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

volatile bool g_mode_running = false;

// USE_WEBが0なら、以下はビルドしない(parameter.h)
#if USE_WEB

#define AP_MODE

AsyncWebServer server(80);

#ifdef AP_MODE
const char * ssid = "SRDC_STD";
const char * password = "12345678";
#else
const char * ssid = "使用しているルータのSSID";
const char * password = "ルータのパスワード";
#endif

// Web表示用の平滑化。リクエストごとに.valueを5個ためてメディアンを返す(STEP8_GUIDE.md §10)。
// ch: 0=左 1=右 2=前
#define WEB_SEN_MED_N 5

static short webSenStable(unsigned char ch, short v)
{
  static short hist[3][WEB_SEN_MED_N];
  static unsigned char pos[3];
  static bool full[3];

  hist[ch][pos[ch]] = v;
  if (++pos[ch] >= WEB_SEN_MED_N) {
    pos[ch] = 0;
    full[ch] = true;
  }

  unsigned char n = full[ch] ? WEB_SEN_MED_N : pos[ch];
  if (n == 0) return v;  // まだ1個も貯まっていない

  short s[WEB_SEN_MED_N];
  for (unsigned char i = 0; i < n; i++) s[i] = hist[ch][i];
  for (unsigned char i = 1; i < n; i++) {  // 挿入ソート
    short k = s[i];
    int j = i - 1;
    while (j >= 0 && s[j] > k) {
      s[j + 1] = s[j];
      j--;
    }
    s[j + 1] = k;
  }
  return s[n / 2];  // メディアン
}

// WiFiの送信で電源電圧が下がり、ブラウンアウト(リセット)が起きるのを防ぐため送信出力を下げる
// (STEP8_GUIDE.md §7)
#define WEB_WIFI_TX_POWER WIFI_POWER_8_5dBm

// --- トップページ HTML 生成 ----------------------------------------------------
// セクションごとの関数に分割している(STEP8_GUIDE.md §10参照)

// トップページの先頭(DOCTYPEから迷路マップの表示領域まで)のHTMLを返す。値は埋め込まない
static String htmlPageHead(void)
{
  return R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>SRDC_STD_WebServer</title>
<style>
  html {
    font-family: Helvetica;
    display: inline-block;
    margin: 0px auto;
    text-align: center;
  }
  h1 {
    font-size: 3.0rem;
    color: blue;
  }
  #map {
    display: inline-block;
    padding: 12px;
    background: #222;
    color: #fff;
    font-family: monospace;
    text-align: left;
    line-height: 1.1;
  }
  .unknown { color: #f44; }
  .virtual { color: #fc0; }
  .notes { text-align: left; max-width: 640px; margin: 0 auto; font-size: 0.85rem; }
  .notes li { margin-bottom: 0.6em; }
</style>
</head>
<body>
<h1>SRDC_STD_Parameter</h1>
<form action="/get">
<p><h2>Maze Map</h2></p>
<pre id="map">Loading...</pre>
<br>
)HTML";
}

// 電池電圧の表示部分のHTMLを返す(id="voltage"をJSが定期更新)
static String htmlBatterySection(void)
{
  String html = R"HTML(<p><h2>battery Value</h2></p>
<table align="center">
<tr><td id="voltage">)HTML";
  html += String(g_sensor.battery_value);
  html += R"HTML(</td></tr>
</table>
<br>
)HTML";
  return html;
}

// センサ値の表示部分のHTMLを返す(id="left_value"などをJSが定期更新)
static String htmlSensorValueSection(void)
{
  String html = R"HTML(<p><h2>Sensor Value</h2></p>
<table align="center" border="1">
<tr><th></th><th>Left</th><th>Right</th></tr>
<tr><th>SIDE VALUE</th><td id="left_value">)HTML";
  html += String(g_sensor.sen_l.value);
  html += R"HTML(</td><td id="right_value">)HTML";
  html += String(g_sensor.sen_r.value);
  html += R"HTML(</td></tr>
<tr><th>FRONT VALUE</th><td colspan="2" id="front_value">)HTML";
  html += String(g_sensor.sen_f.value);
  html += R"HTML(</td></tr>
</table>
<br>
<br>
)HTML";
  return html;
}

// nameがkey、初期値がvalueの入力欄1つのHTMLを返す。nameはparameters.txtのキーと同じにする
// (保存時にparamSet()へそのまま渡すため)
static String inputBox(const String & key, const String & value)
{
  return String("<input name=\"") + key + "\" type=\"text\" size=\"10\" value=" + value + ">";
}

// 壁センサのGain・基準値・しきい値(ベース値)と倍率の入力欄、Saveボタンを含む部分のHTMLを返す
static String htmlSensorParameterSection(void)
{
  const t_sensor_base & b = g_sensor.base;
  String html = R"HTML(<p><h2>Sensor Parameter</h2></p>
<table align="center">
<tr><th>Gain</th><td>)HTML";
  html += inputBox("con_kp", String(g_run.con_wall.kp, 3));
  html += R"HTML(</td></tr>
<tr><th>Gain D</th><td>)HTML";
  html += inputBox("con_kd", String(g_run.con_wall.kd, 3));
  html += R"HTML(</td></tr>
<tr><th>Sensor ratio</th><td>)HTML";
  html += inputBox("sen_ratio", String(g_sensor.ratio_pct));
  html += R"HTML(%</td></tr>
</table>
<p>下の表はベース値。判定には「ベース値 × Sensor ratio」を使う(括弧内が実際の値)</p>
<table align="center">
<tr><th></th><th>Left</th><th>Right</th></tr>
<tr><th>SIDE REF</th><td>)HTML";
  html += inputBox("ref_sen_l", String(b.ref_l)) + " (" + String(g_sensor.sen_l.ref) + ")";
  html += "</td><td>";
  html += inputBox("ref_sen_r", String(b.ref_r)) + " (" + String(g_sensor.sen_r.ref) + ")";
  html += R"HTML(</td></tr>
<tr><th>SIDE Threshold</th><td>)HTML";
  html += inputBox("th_sen_l", String(b.th_l)) + " (" + String(g_sensor.sen_l.th_wall) + ")";
  html += "</td><td>";
  html += inputBox("th_sen_r", String(b.th_r)) + " (" + String(g_sensor.sen_r.th_wall) + ")";
  html += R"HTML(</td></tr>
<tr><th>FRONT Threshold</th><td colspan="2">)HTML";
  html += inputBox("th_sen_f", String(b.th_f)) + " (" + String(g_sensor.sen_f.th_wall) + ")";
  html += R"HTML(</td></tr>
<tr><th>FRONT measured(wall / no wall)</th><td colspan="2">)HTML";
  html += String(b.f_wall) + " / " + String(b.f_nowall);
  html += R"HTML(</td></tr>
<tr><th>SIDE Threshold(Slalom)</th><td>)HTML";
  html += inputBox("th_sen_l_slalom", String(b.th_l_slalom)) + " (" +
          String(g_sensor.sen_l.th_wall_slalom) + ")";
  html += "</td><td>";
  html += inputBox("th_sen_r_slalom", String(b.th_r_slalom)) + " (" +
          String(g_sensor.sen_r.th_wall_slalom) + ")";
  html += R"HTML(</td></tr>
<tr><th>FRONT Approach Threshold</th><td colspan="2">)HTML";
  html += inputBox("th_sen_f_approach", String(b.th_approach)) + " (" +
          String(g_sensor.th_approach) + ")";
  html += R"HTML(</td></tr>
<tr><th>FRONT Approach Threshold(Slalom)</th><td colspan="2">)HTML";
  html += inputBox("th_sen_f_approach_slalom", String(b.th_approach_slalom)) + " (" +
          String(g_sensor.th_approach_slalom) + ")";
  html += R"HTML(</td></tr>
</table>
<br>
<br>
<input type="submit" value="Save">
<br>
<br>
)HTML";
  return html;
}

// タイヤ直径・トレッド幅の入力欄のHTMLを返す
static String htmlTireParameterSection(void)
{
  String html = R"HTML(<p><h2>Tire Parameter</h2></p>
<table align="center">
<tr><th>TIRE_DIAMETER</th><td>)HTML";
  html += inputBox("tire_d", String(g_run.tire_diameter, 3));
  html += R"HTML(mm</td></tr>
<tr><th>TREAD_WIDTH</th><td>)HTML";
  html += inputBox("tread_w", String(g_run.tread_width, 3));
  html += R"HTML(mm</td></tr>
</table>
<br>
<br>
)HTML";
  return html;
}

// 迷路の大きさ・ゴール座標の入力欄のHTMLを返す
static String htmlGoalParameterSection(void)
{
  String html = R"HTML(<p><h2>GOAL Parameter</h2></p>
<table align="center">
<tr><th></th><th>X</th><th>Y</th></tr>
<tr><th>MAZE SIZE</th><td>)HTML";
  html += inputBox("maze_x", String(g_map.maze_x));
  html += "</td><td>";
  html += inputBox("maze_y", String(g_map.maze_y));
  html += R"HTML(</td></tr>
<tr><th>AXIS</th><td>)HTML";
  html += inputBox("goal_x", String(g_map.goal_mx));
  html += "</td><td>";
  html += inputBox("goal_y", String(g_map.goal_my));
  html += R"HTML(</td></tr>
<tr><th>AXIS2</th><td>)HTML";
  html += inputBox("goal_x2", String(g_map.goal_mx2));
  html += "</td><td>";
  html += inputBox("goal_y2", String(g_map.goal_my2));
  html += R"HTML(</td></tr>
</table>
<p>MAZE SIZEは2〜16。変更して保存すると迷路情報(/map.txt)を消去する</p>
<br>
)HTML";
  return html;
}

// 走行パラメータのセット(探索・最短・最速)の接尾辞。スラロームのキーはslalom_*にこれを付ける(設計メモ §12)
static const char * const RUN_SET_SUFFIX[RUN_SET_NUM] = {"", "_fast", "_faster"};

// セットの表の1行。keys[id]が空のセットはその値を使わないので「-」を表示する
static String runSetRow(
  const char * label, const char * unit, const String keys[RUN_SET_NUM],
  String (*value)(const t_run_set &))
{
  String html = String("<tr><th>") + label + "</th>";
  for (int id = 0; id < RUN_SET_NUM; id++) {
    html += "<td>";
    html += (keys[id].length() > 0) ? inputBox(keys[id], value(g_run.run_set[id])) : String("-");
    html += "</td>";
  }
  return html + "<td>" + unit + "</td></tr>\n";
}

// スラロームの項目の行。キーはbaseにセットの接尾辞を付けたもの
static String runSetSlalomRow(
  const char * label, const char * unit, const char * base, String (*value)(const t_run_set &))
{
  String keys[RUN_SET_NUM];
  for (int id = 0; id < RUN_SET_NUM; id++) keys[id] = String(base) + RUN_SET_SUFFIX[id];
  return runSetRow(label, unit, keys, value);
}

// 走行パラメータのセット(速度・加減速度・スラローム)の入力欄と、計算した張り出しの表示のHTMLを返す
static String htmlRunSetSection(void)
{
  String html = R"HTML(<p><h2>Run Parameter Set</h2></p>
<p>探索はモード1〜3とモード4・5の復路、最短はモード4・5の往路、最速はモード8で使う。調整モードはAdjust setで選んだセット</p>
<table align="center" border="1">
<tr><th></th><th>Search</th><th>Fast</th><th>Faster</th><th></th></tr>
)HTML";
  const String speed_keys[RUN_SET_NUM] = {"search_speed", "max_speed", "max_speed_faster"};
  const String accel_keys[RUN_SET_NUM] = {
    "search_accel", "search_accel_fast", "search_accel_faster"};
  const String straight_keys[RUN_SET_NUM] = {"", "fast_accel", "fast_accel_faster"};
  html +=
    runSetRow("Speed", "mm/s", speed_keys, [](const t_run_set & s) { return String(s.speed); });
  html +=
    runSetRow("Accel", "m/s^2", accel_keys, [](const t_run_set & s) { return String(s.accel, 3); });
  html += runSetRow("Straight accel", "m/s^2", straight_keys, [](const t_run_set & s) {
    return String(s.straight_accel, 3);
  });
  html += runSetSlalomRow("Slalom speed", "mm/s", "slalom_speed", [](const t_run_set & s) {
    return String(s.slalom_speed);
  });
  html += runSetSlalomRow("Slalom inner ratio", "", "slalom_inner_ratio", [](const t_run_set & s) {
    return String(s.slalom_inner_ratio, 3);
  });
  html += runSetSlalomRow("Slalom outer gain", "", "slalom_outer_gain", [](const t_run_set & s) {
    return String(s.slalom_outer_gain, 3);
  });
  html += runSetSlalomRow("Slalom ramp len", "mm", "slalom_ramp_len", [](const t_run_set & s) {
    return String(s.slalom_ramp_len, 1);
  });
  html += runSetSlalomRow(
    "Slalom tread width", "mm(0ならtread_w)", "slalom_tread_w",
    [](const t_run_set & s) { return String(s.slalom_tread_width, 2); });
  html += runSetSlalomRow(
    "Slalom entry extra", "mm", "slalom_entry_extra",
    [](const t_run_set & s) { return String(s.slalom_entry_extra); });
  html += runSetSlalomRow("Slalom exit extra", "mm", "slalom_exit_extra", [](const t_run_set & s) {
    return String(s.slalom_exit_extra);
  });
  html += runSetSlalomRow("Slalom settle len", "mm", "slalom_settle_len", [](const t_run_set & s) {
    return String(s.slalom_settle_len);
  });
  html += runSetSlalomRow(
    "Slalom front th", "(0なら合わせない)", "slalom_front_th",
    [](const t_run_set & s) { return String(s.slalom_front_th); });
  html += "<tr><th>Slalom offset(計算値)</th>";
  for (int id = 0; id < RUN_SET_NUM; id++) {
    html += "<td>" + String(g_run.run_set[id].slalom_offset, 1) + "</td>";
  }
  html += R"HTML(<td>mm</td></tr>
</table>
<br>
<br>
)HTML";
  return html;
}

// セットに分けない走行パラメータ(超信地旋回・調整モードのセット・壁に当てる動作・壁切れ補正・走り出しの壁制御・
// 前壁で止める距離)の入力欄のHTMLを返す
static String htmlCommonRunParameterSection(void)
{
  String html = R"HTML(<p><h2>Common Run Parameter</h2></p>
<table align="center">
<tr><th>Turn accel</th><td>)HTML";
  html += inputBox("turn_accel", String(g_run.turn_accel, 3));
  html += R"HTML(m/s^2</td></tr>
<tr><th>Adjust set</th><td>)HTML";
  html += inputBox("adjust_set", String(g_run.adjust_set));
  html += R"HTML((0:Search 1:Fast 2:Faster)</td></tr>
<tr><th>Uturn back len</th><td>)HTML";
  html += inputBox("uturn_back_len", String(g_run.uturn_back_len));
  html += R"HTML(mm</td></tr>
<tr><th>Wall return len</th><td>)HTML";
  html += inputBox("wall_return_len", String(g_run.wall_return_len));
  html += R"HTML(mm</td></tr>
<tr><th>Uturn speed</th><td>)HTML";
  html += inputBox("uturn_speed", String(g_run.uturn_speed));
  html += R"HTML(mm/s</td></tr>
<tr><th>Edge pos(R / L)</th><td>)HTML";
  html += inputBox("edge_pos_r", String(g_run.edge_pos_r)) + " / " +
          inputBox("edge_pos_l", String(g_run.edge_pos_l));
  html += R"HTML(mm (0: off)</td></tr>
<tr><th>Accel wall hold</th><td>)HTML";
  html += inputBox("accel_wall_hold", String(g_run.accel_wall_hold));
  html += R"HTML(mm (0: off)</td></tr>
<tr><th>Front stop(th / remain)</th><td>)HTML";
  html += inputBox("front_stop_th", String(g_run.front_stop_th)) + " / " +
          inputBox("front_stop_remain", String(g_run.front_stop_remain));
  html += R"HTML(mm (th 0: off)</td></tr>
<tr><th>Stop wait</th><td>)HTML";
  html += inputBox("stop_wait_ms", String(g_run.stop_wait_ms));
  html += R"HTML(ms</td></tr>
</table>
<br>
<br>
)HTML";
  return html;
}

// Saveボタンとフォームの終わりのHTMLを返す
static String htmlFormEnd(void)
{
  return R"HTML(<input type="submit" value="Save">
</form><br>
)HTML";
}

// 走行モード・調整モードの番号と動作の一覧のHTMLを返す(埋め込む値はADJUST_MODE_EXITのみ)。
// 詳細はSTEP8_GUIDE.md §4・§5参照
static String htmlModeSection(void)
{
  return R"HTML(<hr>
<div class="notes">
<p><h2>走行モード一覧</h2></p>
<table align="center">
<tr><th>No</th><th>挙動</th></tr>
<tr><td>1</td><td>左手法+壁情報記録。ゴール到達かスイッチ押下で停止しFlashへ保存</td></tr>
<tr><td>2</td><td>足立法探索。前センサで区画境界を判定し、スタート→ゴール→スタートと往復してFlashへ保存</td></tr>
<tr><td>3</td><td>足立法探索(モード2のスラローム版)。区画境界から止まらずに曲がる</td></tr>
<tr><td>4</td><td>最短走行。Flashの迷路情報でゴールへ行き、復路はモード2の探索で戻ってFlashへ保存</td></tr>
<tr><td>5</td><td>最短走行(スラローム版)。復路はモード3の探索で戻ってFlashへ保存</td></tr>
<tr><td>6</td><td>Flash上のマップ情報(/map.txt)をボタン操作のみで消去。モータは動かさない</td></tr>
<tr><td>7</td><td>調整メニューへ移行(モータOFF)</td></tr>
<tr><td>8</td><td>最短走行(スラローム版)。直進区間を最速のセット(Faster)のSpeedまで加速し、往路だけ走る(Flashへは保存しない)</td></tr>
</table>
<p><h2>調整モード一覧(モード7から選択)</h2></p>
<table align="center">
<tr><th>No</th><th>挙動</th></tr>
<tr><td>1</td><td>このWebサーバを起動(AP: 192.168.4.1)</td></tr>
<tr><td>2</td><td>右90°→左90°→右180°→左180°の後、右90°旋回×8(計720°)。旋回前後の向きのズレでTREAD_WIDTHを調整</td></tr>
<tr><td>3</td><td>4x4コース最外周をスラローム旋回でつないで周回。直進→旋回→直進のつなぎ・脱調を確認</td></tr>
<tr><td>4</td><td>前壁が見えるまで直進し区画中心で停止。壁際からの収束具合でGain・Gain D(壁制御のPDゲイン)を調整</td></tr>
<tr><td>5</td><td>3区画直進。距離のズレでTIRE_DIAMETERを調整</td></tr>
<tr><td>6</td><td>センサ値・電池電圧をシリアルモニタへ連続表示(いずれかのスイッチで終了)</td></tr>
<tr><td>7</td><td>連続旋回(S字)・旋回直後の直進・U字を一続きに確認</td></tr>
<tr><td>8</td><td>モード2・3の到達判定閾値の実測診断。前壁への走行距離と前センサの値をシリアルへ出力</td></tr>
<tr><td>9</td><td>単発のスラローム旋回の確認(2区画直進した区画で曲がる)。張り出しをシリアルへ出力</td></tr>
<tr><td>10</td><td>前センサ閾値の校正。機体の中心を区画境界に合わせて置き、次の区画の奥の壁あり→なし(2区画先の壁は残す)の順に「決定」で測り、平均をFRONT Thresholdへ保存</td></tr>
<tr><td>11</td><td>Flashに保存した迷路(/map.txt)をシリアルモニタに表示。未知の壁は赤、仮想壁は黄</td></tr>
<tr><td>)HTML" +
         String(ADJUST_MODE_EXIT) +
         R"HTML(</td><td>調整メニューを終了し走行モード選択へ戻る(「決定」の長押しでも戻る)</td></tr>
</table>
</div>
)HTML";
}

// 各パラメータの効果の説明のHTMLを返す(静的、値の埋め込みなし)
static String htmlParameterNotes(void)
{
  return R"HTML(<hr>
<div class="notes">
<p><h2>各パラメータの効果(目安)</h2></p>
<ul>
<li><b>Gain</b>: 壁センサとの距離ずれを補正する強さ。大きいほど壁の中央へ速く収束するが、大きすぎると蛇行・振動・脱調する。小さいと壁に寄ったままなかなか中央に戻らない。</li>
<li><b>Gain D</b>: ずれが変化する速さに対する補正の強さ。中央へ寄るときの行き過ぎを抑える。大きすぎるとセンサの値の揺れを拾って蛇行する。0ならP制御と同じ。</li>
<li><b>Sensor ratio</b>: センサのベース値(SIDE REF・各Threshold)に掛ける倍率[%]。会場で、練習場と同じ置き方をしたときのセンサ値の比を入れると、しきい値をまとめて合わせられる(例: 会場の値が練習場の0.9倍なら90)。</li>
<li><b>SIDE REF</b>: 区画中央にいるときの横センサの目標値。これがずれていると、Gainを合わせても中央からずれた位置に収束してしまう。</li>
<li><b>SIDE/FRONT Threshold</b>: 壁の有無を判定するしきい値。大きすぎると実際は壁があるのに「壁なし」と誤判定(見落とし)し、小さすぎると壁が無いのに「壁あり」と誤判定して不要に曲がる/止まる。</li>
<li><b>FRONT Approach Threshold</b>: モード2で、走行中に前壁が近づいたら区画境界に着いたとみなすしきい値(前センサの値と比べる)。調整モード10で、前壁ありの値から自動で決まる(Slalomも同じ)。大きいほど壁の近くまで進む。小さすぎると手前で止まって旋回時に柱へ接触しやすい。</li>
<li><b>FRONT Approach Threshold(Slalom)</b>: モード3用の同しきい値。モード3も区画境界で判定するが、モード2より速く走るため別の値にしてある。大きすぎると旋回が遅れて外側の壁に寄る。</li>
<li><b>SIDE Threshold(Slalom)</b>: モード3用の側壁判定しきい値。大きすぎると壁を見落とし、小さすぎると無い壁を認識して誤ったUターン等になる。</li>
<li><b>TIRE_DIAMETER</b>: 実際より大きい値にすると走行距離を過小評価し、目標距離に届く前に止めるべき所を通り過ぎてオーバーラン気味になる。小さい値だと逆に手前で止まる(アンダーラン)。直進(モード5など)で狙った距離とのズレを見て補正する。</li>
<li><b>TREAD_WIDTH</b>: 実際より大きい値にすると回転量を過小に見積もり、90°回りきる前に旋回を止めてしまう(曲がり不足)。小さい値だと曲がりすぎる(オーバーターン)。720°旋回(モード2)で向きのズレを見て補正する。スラロームの旋回角もこの値で決まる。</li>
<li><b>Run Parameter Set</b>: 下のSpeed〜Slalom front thは、探索(Search)・最短(Fast)・最速(Faster)のセットごとに持つ。最短・最速の列を変えても探索の走りは変わらない。</li>
<li><b>Speed</b>: 探索の列は迷路探索で区画を走る速度の上限。大きいほど探索は速いが、壁センサの読み取りや姿勢制御が追いつかず衝突・誤判定のリスクが増える。モード1〜3の探索とモード4の旋回前後では、半区画で止まり切れる速度(Accel 1.0では約425mm/s)に自動で抑えられる。この上限には最短・最速でも探索の列の値を使う。最短・最速の列は直線区間を走る最高速度。大きいほどタイムは縮むが、その分加速に必要な距離や、次のカーブ手前での減速が間に合うかの余裕が減る。</li>
<li><b>Accel</b>: 半区画の加減速の急さ(探索の直進、最短・最速では曲がり角・ゴール・スタートの前後の半区画)。大きいほど短い区間でも最高速に届きやすいが、急すぎるとスリップ・脱調しやすい。小さいと滑らかだが、短い区間では目標速度に届く前に距離を使い切り実効速度が落ちる。</li>
<li><b>Straight accel</b>: 最短・最速で複数区画をまとめて走る直進の加減速の急さ(探索では使わない)。大きいほど最高速に早く届き、カーブ手前の減速も短くて済むが、急すぎるとスリップ・脱調しやすい。経路の時間の見積もりにも使う。</li>
<li><b>Slalom speed</b>: スラローム旋回中の並進速度(外輪の基準速度)。旋回の軌跡は速度によらないので、変えても曲がる位置は変わらない。速いほど遠心力でスリップしやすい。</li>
<li><b>Slalom inner ratio</b>: 旋回の中央で内輪をSlalom speedの何倍まで落とすか(0〜0.9)。小さいほど小回りになり、張り出し(Slalom offset)が小さくなる。0でほぼ内輪を軸にした旋回。</li>
<li><b>Slalom outer gain</b>: 旋回の中央で外輪をSlalom speedの何倍増しにするか(0〜1.0)。上げると同じ小回りのまま旋回が速く終わるが、外輪が速くなる分スリップしやすい。</li>
<li><b>Slalom entry extra</b>: 旋回前の直進に足す距離[mm]。正にすると曲がり始める位置が前へ出る。旋回が区画境界より手前で始まり、内側に寄るとき正にする。0なら旋回前の直進はHALF_SECTION − slalom_offset。</li>
<li><b>Slalom exit extra</b>: 旋回後の直進に足す距離[mm]。負にすると次の旋回が早く始まる。続けて曲がった後や前壁のない曲がり角で外へ膨らむなら負に、内へ寄るなら正にする。前壁のある曲がり角はSlalom front thで位置を合わせるので、影響を受けにくい。0なら旋回後の直進はHALF_SECTION − slalom_offset。</li>
<li><b>Slalom settle len</b>: スラロームの前の直進で、減速を区画境界のこの距離[mm]手前で終え、残りをSlalom speedの等速で走ってから曲がる(最短・最速の曲がり角の前と、調整モード3・7)。速い直進から減速した直後に曲がり、旋回が乱れるときに使う。0なら区画境界で減速を終える。</li>
<li><b>Slalom front th</b>: スラロームの前に前壁が見えていて、前センサの値がこれに届いていなければ、届くまで進んでから曲がる(最大15mm)。前センサの値は遅れて出るので、速いセットほど低い値が合う。前壁のある曲がり角で外へ膨らむなら下げ、内へ寄るなら上げる。調整モード10で、前壁ありの値から自動で決まる。0なら合わせない。</li>
<li><b>Slalom ramp len</b>: 旋回の入口・出口で、外輪がこの距離[mm]を走る間に内輪を徐々に落とす/戻す。短いほど張り出しが小さいが、急に曲がり始めるため姿勢が乱れやすい。</li>
<li><b>Slalom offset(計算値)</b>: 上の3つから計算した、区画中心から旋回の開始・終了点までの距離。区画境界から(90 − この値)mm直進してから曲がる。90を超えると区画内に収まらない。</li>
<li><b>Turn accel</b>: <code>rotate()</code>(その場超信地旋回)の加減速の急さ。全セット共通。大きいほど短時間で回れるが、急だと機体が振られる/脱調しやすい。小さいとゆっくり確実だが旋回に時間がかかる。</li>
<li><b>Adjust set</b>: 調整モード(モード7のメニュー)で走るときに使うセット。0は探索、1は最短、2は最速。最短・最速の値をスラロームの確認(調整モード3・7・9)で合わせるときに切り替える。</li>
<li><b>Uturn back len</b> / <b>Wall return len</b> / <b>Uturn speed</b>: 行き止まりUターン(90度旋回→バック→前進×2)とモード2・3のスタート位置合わせでのバック距離・前進距離と速度。バックは壁に確実に当てるため前進より長くし、壁からの位置は前進距離で決まる。</li>
<li><b>Edge pos(R / L)</b>: 横壁が切れたと判定する位置[mm]。区画境界から測る。モード1〜3の等速の直進で、壁が切れた位置からずれを直す(壁切れ補正)。調整モード4で横壁が途中で切れるように置いて走らせ、ログの edge R/L の pos を入れる。0なら、その側では補正しない。</li>
<li><b>Accel wall hold</b>: 旋回やUターンの後に区画中心から走り出してから、この距離[mm]の間は、片側の壁だけで制御するとき壁から離れる向きの補正だけを使う。区画中心では横センサが柱や隣の区画の壁を読み、壁のない側を壁ありと誤って、その壁へ寄せてしまうのを防ぐ。0なら制限しない。</li>
<li><b>Front stop(th / remain)</b>: 前壁のある区画で止まるとき、減速中に前センサの値がthに届いた所を、止まる位置のremain[mm]手前とみなして止まる距離を合わせる。thは調整モード10で、前壁ありの値から自動で決まる。前センサの向きを変えたら、走行ログで止まる位置のremain手前の値を測って入れる。remainを大きくするかthを大きくすると奥で、小さくすると手前で止まる。thが0なら合わせない。</li>
<li><b>Stop wait</b>: 止まるたび(超信地旋回の前後など)に機体が止まるまで待つ時間[ms]。全セット共通。短いほど速いが、短すぎると揺れが残ったまま次の動作を始め、向きがずれることがある。</li>
</ul>
</div>
)HTML";
}

// フォームより後ろの、電池電圧・センサ値・迷路図を定期取得するクライアント側スクリプトを返す
// (静的、値の埋め込みなし)
static String htmlClientScript(void)
{
  return R"HTML(</body>
<script>
var getVoltage = function () {
var xhr = new XMLHttpRequest();
xhr.onreadystatechange = function() {
if (this.readyState == 4 && this.status == 200) {
document.getElementById("voltage").innerHTML = this.responseText;
}
};
xhr.open("GET", "/voltage", true);
xhr.send(null);
};
setInterval(getVoltage, 2000);

var getLeftValue = function () {
var xhr = new XMLHttpRequest();
xhr.onreadystatechange = function() {
if (this.readyState == 4 && this.status == 200) {
document.getElementById("left_value").innerHTML = this.responseText;
}
};
xhr.open("GET", "/left_value", true);
xhr.send(null);
};
setInterval(getLeftValue, 200);

var getRightValue = function () {
var xhr = new XMLHttpRequest();
xhr.onreadystatechange = function() {
if (this.readyState == 4 && this.status == 200) {
document.getElementById("right_value").innerHTML = this.responseText;
}
};
xhr.open("GET", "/right_value", true);
xhr.send(null);
};
setInterval(getRightValue, 200);

var getFrontValue = function () {
var xhr = new XMLHttpRequest();
xhr.onreadystatechange = function() {
if (this.readyState == 4 && this.status == 200) {
document.getElementById("front_value").innerHTML = this.responseText;
}
};
xhr.open("GET", "/front_value", true);
xhr.send(null);
};
setInterval(getFrontValue, 200);

var getMap = function () {
var xhr = new XMLHttpRequest();
xhr.onreadystatechange = function() {
if (this.readyState == 4 && this.status == 200) {
document.getElementById("map").innerHTML = this.responseText;
}
};
xhr.open("GET", "/map", true);
xhr.send(null);
};
getMap();
setInterval(getMap, 1000);
</script>
</html>
)HTML";
}

// トップページ("/")の全HTMLを組み立てる
static String buildTopPageHtml(void)
{
  String html = htmlPageHead();
  html += htmlBatterySection();
  html += htmlSensorValueSection();
  html += htmlSensorParameterSection();
  html += htmlTireParameterSection();
  html += htmlGoalParameterSection();
  html += htmlRunSetSection();
  html += htmlCommonRunParameterSection();
  html += htmlFormEnd();
  html += htmlModeSection();
  html += htmlParameterNotes();
  html += htmlClientScript();
  return html;
}

// 迷路の壁情報をテキスト図としてHTMLに組み立てる("/map"エンドポイント用)
static String buildMazeMapHtml(void)
{
  String map = "";
  map += "+";
  for (int i = 0; i < g_map.maze_x; i++) {
    char wall = g_map.wallDataGet(i, g_map.maze_y - 1, north);
    if (wall == NOWALL) {
      map += "  +";
    } else if (wall == WALL) {
      map += "--+";
    } else if (wall == _UNKNOWN) {
      // ?\? は ?? のこと(??< がトライグラフと見なされないようにする)
      map += "<span class=\"unknown\">?\?</span>+";
    } else {
      map += "<span class=\"virtual\">==</span>+";
    }
  }
  map += "\n";

  for (int j = g_map.maze_y - 1; j >= 0; j--) {
    char west_wall = g_map.wallDataGet(0, j, west);
    if (west_wall == NOWALL) {
      map += " ";
    } else if (west_wall == WALL) {
      map += "|";
    } else if (west_wall == _UNKNOWN) {
      map += "<span class=\"unknown\">?</span>";
    } else {
      map += "<span class=\"virtual\">!</span>";
    }

    for (int i = 0; i < g_map.maze_x; i++) {
      map += "  ";
      char east_wall = g_map.wallDataGet(i, j, east);
      if (east_wall == NOWALL) {
        map += " ";
      } else if (east_wall == WALL) {
        map += "|";
      } else if (east_wall == _UNKNOWN) {
        map += "<span class=\"unknown\">?</span>";
      } else {
        map += "<span class=\"virtual\">!</span>";
      }
    }
    map += "\n+";

    for (int i = 0; i < g_map.maze_x; i++) {
      char south_wall = g_map.wallDataGet(i, j, south);
      if (south_wall == NOWALL) {
        map += "  +";
      } else if (south_wall == WALL) {
        map += "--+";
      } else if (south_wall == _UNKNOWN) {
        // ?\? は ?? のこと(??< がトライグラフと見なされないようにする)
        map += "<span class=\"unknown\">?\?</span>+";
      } else {
        map += "<span class=\"virtual\">==</span>+";
      }
    }
    map += "\n";
  }

  return map;
}

// Wi-Fiアクセスポイントとパラメータ設定用Webサーバーを開始
void webServerSetup(void)
{
  // 2回目以降はアクセスポイントとハンドラを作り直さない
  static bool started = false;
  if (started) {
    Serial.println("ESP32_WebServer already running");
    return;
  }

#ifdef AP_MODE
  WiFi.softAP(ssid, password);
  WiFi.setTxPower(WEB_WIFI_TX_POWER);
  IPAddress myIP = WiFi.softAPIP();
  Serial.println(myIP);
  Serial.printf("WiFi TX power = %d (0.25dBm units)\r\n", WiFi.getTxPower());
#else
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  if (WiFi.waitForConnectResult() != WL_CONNECTED) {
    Serial.printf("WiFi Failed!\n");
    return;
  }
  WiFi.setTxPower(WEB_WIFI_TX_POWER);
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());
#endif

  server.on("/", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/html", buildTopPageHtml());
  });

  server.on("/voltage", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/plain", String(g_sensor.battery_value) + "mV");
  });

  server.on("/left_value", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/plain", String(webSenStable(0, g_sensor.sen_l.value)));
  });

  server.on("/right_value", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/plain", String(webSenStable(1, g_sensor.sen_r.value)));
  });

  server.on("/front_value", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/plain", String(webSenStable(2, g_sensor.sen_f.value)));
  });

  server.on("/map", HTTP_GET, [](AsyncWebServerRequest * request) {
    request->send(200, "text/html", buildMazeMapHtml());
  });

  server.on("/get", HTTP_GET, [](AsyncWebServerRequest * request) {
    // 走行中に保存すると、割り込みを止めたり迷路情報を消したりしてしまう
    if (g_mode_running) {
      request->send(409, "text/plain", "running: not saved");
      return;
    }
    const short old_maze_x = g_map.maze_x, old_maze_y = g_map.maze_y;
    for (int i = 0; i < paramCount(); i++) {
      const char * key = paramKey(i);
      if (request->hasParam(key)) paramSet(key, request->getParam(key)->value());
    }
    paramCommit(old_maze_x, old_maze_y);
    Serial.println("saved");

    buzzerEnable(INC_FREQ);
    delay(30);
    buzzerDisable();
    request->redirect("/");
  });

  server.begin();
  started = true;
  Serial.println("ESP32_WebServer start!");
}

#endif  // USE_WEB
