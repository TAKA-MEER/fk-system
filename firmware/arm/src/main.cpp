// アームの制御器ファーム（WP-ARM-02）。DetailedDesign-arm.md §5・§6・§7。
// ここでは判定をしない。制御の周期（10 ms）で読む → ArmMachine::step() →
// 出力するだけ。止める条件を足さない（判定は lib/arm_core だけ）。
// ここで持つのは Wi-Fi・/ws/ui（画面）・/ws/module（昇降部）・NVS への
// 基準合わせの保存・WS のタスクと制御の周期の受け渡しだけ。
#include <Arduino.h>
#include <ArduinoOTA.h>  // ファームのネットワーク経由の更新（§15）
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <WebSocketsClient.h>
#include <WiFi.h>
#include <WiFiUdp.h>  // 警告の音の頼み（§16.3）
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/task.h>

#include <cstdio>  // snprintf（update フレーム）
#include <cstring>
#include <string>  // WarnLink::reason（状態の配信の warn.reason）

#include "angle.h"
#include "arm_codec.h"
#include "arm_machine.h"
#include "config.h"
#include "faults.h"
#include "hal_esp32.h"
#include "measure_machine.h"  // 測定の流れ（§13.2）
#include "ota_gate.h"  // 更新を受け付けるか（§15.2）
#include "warn_link.h"  // 警告の音の頼み（§16.2。判定はここ。送り・受けはこのファイル）
#include "tip_machine.h"  // 先端の手動操作（§12）
#include "web_assets.h"  // 生成物（scripts/embed_web.py が web/ から作る）

// 無線 AP の SSID とパスワード・昇降部の IP はコードに直書きしない。
// secrets.h が無い状態でもビルドは通す（空の値で組む。WiFi に繋がないだけ）。
#if __has_include("secrets.h")
#include "secrets.h"
#else
#warning "include/secrets.h が無いので WiFi には繋がない。secrets.h.example をコピーして作ること"
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#define ARM_LIFT_IP ""
#endif

namespace {

// 判定の値（src/config.h から ArmConfig へ写すだけ。判定は arm_core）
ArmConfig make_cfg() {
  ArmConfig cfg;
  cfg.duty_max = ARM_DUTY_MAX;
  cfg.duty_min = ARM_DUTY_MIN;
  cfg.jog_duty_raise = ARM_JOG_DUTY_RAISE;
  cfg.jog_duty_lower = ARM_JOG_DUTY_LOWER;
  cfg.duty_max_raise = ARM_DUTY_MAX_RAISE;
  cfg.duty_max_lower = ARM_DUTY_MAX_LOWER;
  cfg.duty_min_lower = ARM_DUTY_MIN_LOWER;
  cfg.duty_ramp_per_s = ARM_DUTY_RAMP_PER_S;
  cfg.slow_zone_deg = ARM_SLOW_ZONE_DEG;
  cfg.slow_zone_lower_deg = ARM_SLOW_ZONE_LOWER_DEG;
  cfg.deadband_deg = ARM_DEADBAND_DEG;
  cfg.rehold_deg = ARM_REHOLD_DEG;
  cfg.stow_creep_deg = ARM_STOW_CREEP_DEG;
  cfg.sw_tol_deg = ARM_SW_TOL_DEG;
  cfg.angle_min_deg = ARM_ANGLE_MIN_DEG;
  cfg.angle_max_deg = ARM_ANGLE_MAX_DEG;
  cfg.adc_rail_lo = ARM_ADC_RAIL_LO;
  cfg.adc_rail_hi = ARM_ADC_RAIL_HI;
  cfg.cal_min_span = ARM_CAL_MIN_SPAN;
  cfg.angle_ema = ARM_ANGLE_EMA;
  cfg.stall_window_ms = ARM_STALL_WINDOW_MS;
  cfg.stall_min_deg = ARM_STALL_MIN_DEG;
  cfg.move_timeout_ms = ARM_MOVE_TIMEOUT_MS;
  cfg.ui_hold_timeout_ms = ARM_UI_HOLD_TIMEOUT_MS;
  cfg.ui_link_timeout_ms = ARM_UI_LINK_TIMEOUT_MS;
  cfg.precheck_timeout_ms = ARM_PRECHECK_TIMEOUT_MS;
  cfg.lift_state_timeout_ms = ARM_LIFT_STATE_TIMEOUT_MS;
  cfg.arm_period_ms = ARM_ARM_PERIOD_MS;
  cfg.over_raise_deg = ARM_OVER_RAISE_DEG;
  cfg.tip_step_hz = ARM_TIP_STEP_HZ;
  cfg.tip_dir_down = ARM_TIP_DIR_DOWN;
  cfg.tip_range_period_ms = ARM_TIP_RANGE_PERIOD_MS;
  cfg.tip_range_timeout_ms = ARM_TIP_RANGE_TIMEOUT_MS;
  cfg.pc_link_timeout_ms = ARM_PC_LINK_TIMEOUT_MS;
  cfg.lift_cmd_period_ms = ARM_LIFT_CMD_PERIOD_MS;
  cfg.meas_lower_speed = ARM_MEAS_LOWER_SPEED;
  cfg.meas_raise_speed = ARM_MEAS_RAISE_SPEED;
  cfg.meas_range_target_min = ARM_MEAS_RANGE_TARGET_MIN;
  cfg.meas_range_target_max = ARM_MEAS_RANGE_TARGET_MAX;
  cfg.meas_range_confirm = ARM_MEAS_RANGE_CONFIRM;
  cfg.meas_lower_max_mm = ARM_MEAS_LOWER_MAX_MM;
  cfg.meas_tip_max_steps = ARM_MEAS_TIP_MAX_STEPS;
  cfg.warn_preroll_ms = ARM_WARN_PREROLL_MS;
  cfg.warn_period_ms = ARM_WARN_PERIOD_MS;
  cfg.warn_reply_timeout_ms = ARM_WARN_REPLY_TIMEOUT_MS;
  cfg.warn_off_repeat = ARM_WARN_OFF_REPEAT;
  return cfg;
}

ArmConfig g_cfg = make_cfg();
WarnLink g_warn{g_cfg};  // 警告の音の頼み（§16.2。周期・返事の判定だけを持つ）
WiFiUDP g_warn_udp;      // 警告の音の送り・受け（§16.3。1 つのソケットで両方）
bool g_warn_udp_started = false;
ArmMachine g_machine{g_cfg};
TipMachine g_tip{g_cfg};  // 先端の手動操作（§12。ArmMachine と同じ周期で呼ぶ）
MeasureMachine g_meas{g_cfg};  // 測定の流れ（§13.2。TipMachine のあとに呼ぶ）
ArmEsp32Hal g_hal;

// 先端の向き（前回の TipMachine の出力。ArmMachine の tip_moving へ入れる）
TipOutput g_last_tip;

// 測定の流れの出力（前回の MeasureMachine の出力。ArmMachine の measure_active と
// TipMachine の measure_active・measure_dir へ入れる。本番と同じ順で呼ぶ）
MeasureOutput g_last_meas;

// 先端の距離計の読み（§12.3。制御の周期とは別のタスクで読む）
struct TipRangeShared {
  bool valid = false;
  int mm = 0;
  bool enabled = true;  // tip_range が付いているか（制御の周期が更新する）
};
TipRangeShared g_tip_range;
portMUX_TYPE g_tip_range_mux = portMUX_INITIALIZER_UNLOCKED;

void set_tip_range(bool valid, int mm) {
  portENTER_CRITICAL(&g_tip_range_mux);
  g_tip_range.valid = valid;
  g_tip_range.mm = mm;
  portEXIT_CRITICAL(&g_tip_range_mux);
}

TipRangeShared snapshot_tip_range() {
  portENTER_CRITICAL(&g_tip_range_mux);
  TipRangeShared copy = g_tip_range;
  portEXIT_CRITICAL(&g_tip_range_mux);
  return copy;
}

void set_tip_range_enabled(bool enabled) {
  portENTER_CRITICAL(&g_tip_range_mux);
  g_tip_range.enabled = enabled;
  portEXIT_CRITICAL(&g_tip_range_mux);
}

// 距離計は制御の周期とは別に読む（I2C が詰まっても制御の周期を止めない §12.3）。
// tip_range がオフなら読まない（§12.3）
void tip_range_task(void* /*arg*/) {
  while (true) {
    const TipRangeShared snap = snapshot_tip_range();
    if (!snap.enabled) {
      set_tip_range(false, 0);
    } else {
      int mm = 0;
      if (g_hal.read_tip_range(&mm)) {
        set_tip_range(true, mm);
      } else {
        set_tip_range(false, 0);
      }
    }
    vTaskDelay(pdMS_TO_TICKS(ARM_TIP_RANGE_PERIOD_MS));
  }
}

AsyncWebServer server(ARM_HTTP_PORT);
AsyncWebSocket ws_ui(ARM_WS_UI_PATH);
AsyncWebSocket ws_pc(ARM_WS_PC_PATH);  // 本システムとの口（§13.1。1 本だけ。2 本目は閉じる）

// --- 画面の指示（/ws/ui）と制御の周期の受け渡し ---
// AsyncWebSocket の受信コールバックは AsyncTCP のタスクで走る（loop() とは別）。
// 制御の周期は 1 周期に 1 件ずつしか ArmInput.ui に入れないので、
// 受けた指示をキューに積んでおき、制御の周期で 1 つずつ取り出す。
constexpr int kUiQueueDepth = 32;
QueueHandle_t g_ui_queue = nullptr;

// 更新中（§15.3）。ArduinoOTA.handle() は受け終わるまで戻らないので、止まっている間に
// 来た操作は失敗して戻ったあとも効かせない。キューに積まずに捨てるため、
// 受信コールバック（AsyncTCP のタスク）からも見る旗にする
volatile bool g_updating = false;

void post_ui(const UiMsg& msg) {
  if (g_updating) {
    return;  // 更新の途中は受け付けない（§15.3）
  }
  if (g_ui_queue != nullptr) {
    xQueueSend(g_ui_queue, &msg, 0);  // 溢れたら捨てる（新しい周期でまた来る）
  }
}

bool take_ui(UiMsg* out) {
  return g_ui_queue != nullptr && xQueueReceive(g_ui_queue, out, 0) == pdTRUE;
}

// --- 本システムの指示（/ws/pc）と制御の周期の受け渡し ---
// 画面の指示と同じくキューに積んでおき、制御の周期で 1 つずつ取り出す
QueueHandle_t g_pc_queue = nullptr;

void post_pc(const PcMsg& msg) {
  if (g_updating) {
    return;  // 更新の途中は受け付けない（§15.3）
  }
  if (g_pc_queue != nullptr) {
    xQueueSend(g_pc_queue, &msg, 0);  // 溢れたら捨てる（新しい周期でまた来る）
  }
}

bool take_pc(PcMsg* out) {
  return g_pc_queue != nullptr && xQueueReceive(g_pc_queue, out, 0) == pdTRUE;
}

// 更新の途中に積まれた操作を全部捨てる（§15.3。onError で呼ぶ）。
// 止まっていた間の hold・ping は古いので、捨てても途絶の扱いと同じになる
void drain_queues() {
  UiMsg uimsg;
  while (take_ui(&uimsg)) {
  }
  PcMsg pcmsg;
  while (take_pc(&pcmsg)) {
  }
}

// --- 昇降部の state と arm の受け渡し（/ws/module のタスクと制御の周期） ---
struct LiftShared {
  bool have_state = false;
  LiftArmState state;
  LiftFullState full;  // 測定の流れに要る欄（高さ・持ち主・goto の結果 §13.2）
  uint32_t state_at_ms = 0;
  ArmTri arm_out_to_send = ArmTri::NUL;
};
LiftShared g_lift;
portMUX_TYPE g_lift_mux = portMUX_INITIALIZER_UNLOCKED;

void set_lift_state(const LiftArmState& state, const LiftFullState& full, uint32_t at_ms) {
  portENTER_CRITICAL(&g_lift_mux);
  g_lift.have_state = true;
  g_lift.state = state;
  g_lift.full = full;
  g_lift.state_at_ms = at_ms;
  portEXIT_CRITICAL(&g_lift_mux);
}

// --- 昇降部への昇降の命令（測定の流れ §13.2）と制御の周期の受け渡し ---
// 制御の周期は MeasureMachine の出力をそのままキューに入れる。
// hold・goto は lift_client_task が ARM_LIFT_CMD_PERIOD_MS ごとに送り、
// stop・release はすぐ送る（止めるのが遅れないようにする）。
struct LiftCmdShared {
  bool has_continuous = false;
  LiftCmd continuous;
  uint32_t continuous_press = 0;
  LiftCmd discrete[8];
  int discrete_count = 0;
};
LiftCmdShared g_lift_cmd;
portMUX_TYPE g_lift_cmd_mux = portMUX_INITIALIZER_UNLOCKED;

void post_lift_cmd(const LiftCmd& cmd) {
  portENTER_CRITICAL(&g_lift_cmd_mux);
  if (cmd.kind == LiftCmdKind::HOLD_DOWN || cmd.kind == LiftCmdKind::GOTO) {
    g_lift_cmd.has_continuous = true;
    g_lift_cmd.continuous = cmd;
  } else if (cmd.kind == LiftCmdKind::HOLD_STOP || cmd.kind == LiftCmdKind::RELEASE) {
    g_lift_cmd.has_continuous = false;  // 動いている命令は止める
    if (g_lift_cmd.discrete_count < 8) {
      g_lift_cmd.discrete[g_lift_cmd.discrete_count++] = cmd;
    }
  }
  portEXIT_CRITICAL(&g_lift_cmd_mux);
}

LiftCmdShared snapshot_lift_cmd() {
  portENTER_CRITICAL(&g_lift_cmd_mux);
  LiftCmdShared copy = g_lift_cmd;
  portEXIT_CRITICAL(&g_lift_cmd_mux);
  return copy;
}

void clear_continuous() {
  portENTER_CRITICAL(&g_lift_cmd_mux);
  g_lift_cmd.has_continuous = false;
  portEXIT_CRITICAL(&g_lift_cmd_mux);
}

void clear_discrete(int served) {
  portENTER_CRITICAL(&g_lift_cmd_mux);
  for (int i = served; i < g_lift_cmd.discrete_count; ++i) {
    g_lift_cmd.discrete[i - served] = g_lift_cmd.discrete[i];
  }
  g_lift_cmd.discrete_count -= served;
  portEXIT_CRITICAL(&g_lift_cmd_mux);
}

LiftShared snapshot_lift() {
  portENTER_CRITICAL(&g_lift_mux);
  LiftShared copy = g_lift;
  portEXIT_CRITICAL(&g_lift_mux);
  return copy;
}

void set_arm_out_to_send(ArmTri value) {
  portENTER_CRITICAL(&g_lift_mux);
  g_lift.arm_out_to_send = value;
  portEXIT_CRITICAL(&g_lift_mux);
}

// --- 画面の配信（embed_web.py の生成物。gzip 済み） ---
struct WebAsset {
  const char* path;
  const uint8_t* data;
  size_t len;
  const char* type;
};

const WebAsset kWebAssets[] = {
    {"/", WEB_INDEX_HTML_GZ, WEB_INDEX_HTML_GZ_LEN, "text/html"},
    {"/index.html", WEB_INDEX_HTML_GZ, WEB_INDEX_HTML_GZ_LEN, "text/html"},
    {"/app.js", WEB_APP_JS_GZ, WEB_APP_JS_GZ_LEN, "application/javascript"},
    {"/style.css", WEB_STYLE_CSS_GZ, WEB_STYLE_CSS_GZ_LEN, "text/css"},
};

void serve_web(AsyncWebServerRequest* request, const char* path) {
  for (size_t i = 0; i < sizeof(kWebAssets) / sizeof(kWebAssets[0]); ++i) {
    if (std::strcmp(path, kWebAssets[i].path) == 0) {
      AsyncWebServerResponse* response =
          request->beginResponse(200, kWebAssets[i].type, kWebAssets[i].data, kWebAssets[i].len);
      response->addHeader("Content-Encoding", "gzip");
      request->send(response);
      return;
    }
  }
  request->send(404, "text/plain", "not found");
}

// 画面・本システムから受ける 1 フレームの上限。指示は 200 バイトに収まる。超えたものは捨てる。
// 昇降部の state はこれより長いので別（kLiftStateTextMax・decode_lift_frame）。
constexpr size_t kFrameMax = 1024;

void on_ui_ws_event(AsyncWebSocket* /*ws*/, AsyncWebSocketClient* client, AwsEventType type,
                    void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      Serial.printf("[ws] 画面 #%u が繋がりました\n", client->id());
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("[ws] 画面 #%u が切れました\n", client->id());
      break;
    case WS_EVT_DATA: {
      AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
      if (info == nullptr || !info->final || info->index != 0 || info->len != len ||
          info->opcode != WS_TEXT || len > kFrameMax) {
        return;
      }
      // WS のフレームは NUL 終端されていない。decode_ui は C 文字列なので写す。
      static char text[kFrameMax + 1];  // AsyncTCP の 1 タスクからしか呼ばない
      std::memcpy(text, data, len);
      text[len] = '\0';
      UiMsg msg;
      if (decode_ui(text, &msg)) {
        post_ui(msg);
      }
      break;
    }
    default:
      break;
  }
}

void on_pc_ws_event(AsyncWebSocket* /*ws*/, AsyncWebSocketClient* client, AwsEventType type,
                    void* arg, uint8_t* data, size_t len) {
  switch (type) {
    case WS_EVT_CONNECT:
      // /ws/pc は 1 本だけ（§13.1）。2 本目は繋いだ時点で閉じる
      if (ws_pc.count() > 1) {
        Serial.printf("[ws] 本システム #%u は 2 本目なので閉じます\n", client->id());
        client->close();
        break;
      }
      Serial.printf("[ws] 本システム #%u が繋がりました\n", client->id());
      break;
    case WS_EVT_DISCONNECT:
      Serial.printf("[ws] 本システム #%u が切れました\n", client->id());
      break;
    case WS_EVT_DATA: {
      AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
      if (info == nullptr || !info->final || info->index != 0 || info->len != len ||
          info->opcode != WS_TEXT || len > kFrameMax) {
        return;
      }
      // WS のフレームは NUL 終端されていない。decode_pc は C 文字列なので写す。
      static char text[kFrameMax + 1];  // AsyncTCP の 1 タスクからしか呼ばない
      std::memcpy(text, data, len);
      text[len] = '\0';
      PcMsg msg;
      if (decode_pc(text, &msg)) {
        post_pc(msg);
      }
      break;
    }
    default:
      break;
  }
}

// WiFi は待たない。繋がる前も制御の周期は回り、ArmMachine が止める
void start_wifi() {
  WiFi.mode(WIFI_STA);
  if (WIFI_SSID[0] == '\0') {
    Serial.println("[wifi] SSID が無いので繋がない（制御の周期は回り続ける）");
    return;
  }
  WiFi.setSleep(false);
  WiFi.setHostname(ARM_MDNS_NAME);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("[wifi] %s に繋ぎに行く（待つのは loop() で確認する）\n", WIFI_SSID);
}

void start_mdns() {
  if (!MDNS.begin(ARM_MDNS_NAME)) {
    Serial.println("[mdns] 始められませんでした（IP アドレスで直接つないでください）");
    return;
  }
  MDNS.addService("http", "tcp", ARM_HTTP_PORT);
  MDNS.enableArduino(ARM_OTA_PORT, false);  // espota が fk-arm.local を引けるように（§15.4）
  Serial.printf("[mdns] http://%s.local:%u/（画面）\n", ARM_MDNS_NAME, ARM_HTTP_PORT);
}

// /ws/ui へだけ update フレームを送る（/ws/pc には送らない。本システムからは通信が切れたのと同じに見える §15.3）
void send_update_frame(const char* phase) {
  char text[64];
  std::snprintf(text, sizeof(text), "{\"t\":\"update\",\"phase\":\"%s\"}", phase);
  ws_ui.textAll(text);
}

// ArduinoOTA を始める（Wi-Fi に初めて繋がったとき 1 回。§15.4。パスワードはかけない）
void start_ota() {
  ArduinoOTA.setHostname(ARM_MDNS_NAME);
  ArduinoOTA.setPort(ARM_OTA_PORT);
  ArduinoOTA.setMdnsEnabled(false);  // mDNS は start_mdns() が持つ
  ArduinoOTA.onStart([]() {
    g_updating = true;  // 以後 /ws/ui・/ws/pc の受信はキューに積まずに捨てる
    g_hal.motor_set(0.0);  // ドラムの PWM を 0 にする（腕はドラムがその場で保つ）
    g_hal.set_tip_dir(0);  // 先端の向きを停止にする（励磁を切る）
    send_update_frame("start");
    Serial.println("[ota] 更新を始めます");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("[ota] 書き終えました。再起動します");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("[ota] 失敗しました（%u）。前の版のまま動きます\n",
                  static_cast<unsigned>(error));
    drain_queues();  // 更新の途中に積まれた操作を全部捨てる
    g_updating = false;
    send_update_frame("failed");
  });
  ArduinoOTA.begin();
}

// 警告の音の頼み（§16.3）。制御の周期のあとに呼ぶ。WarnLink が出したフレームを
// th のラズパイ（ARM_WARN_HOST:ARM_WARN_PORT）へ UDP で送り、返事をブロックせずに読む。
// Wi-Fi が切れている間は送らない（audible は返事の途絶で false になる）。
// ローカルのポートは任意（このソケットで送るので、返事はここへ戻ってくる）。
void poll_warn(bool warn_on, uint32_t now) {
  char frame[128];
  const size_t len = g_warn.update(warn_on, now, frame, sizeof(frame));
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }
  if (!g_warn_udp_started) {
    g_warn_udp.begin(57654);
    g_warn_udp_started = true;
  }
  if (len > 0 && g_warn_udp.beginPacket(ARM_WARN_HOST, ARM_WARN_PORT)) {
    g_warn_udp.write(reinterpret_cast<const uint8_t*>(frame), len);
    g_warn_udp.endPacket();
  }
  int packet = g_warn_udp.parsePacket();
  while (packet > 0) {
    char buf[256];
    const int n = g_warn_udp.read(buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      g_warn.on_reply_json(buf, now);
    }
    packet = g_warn_udp.parsePacket();
  }
}

void poll_wifi(uint32_t now) {
  if (WIFI_SSID[0] == '\0') {
    return;
  }
  static uint32_t last_ms = 0;
  static bool mdns_started = false;
  if (now - last_ms < ARM_WIFI_POLL_MS) {
    return;
  }
  last_ms = now;
  if (WiFi.status() == WL_CONNECTED) {
    if (!mdns_started) {
      start_mdns();
      start_ota();
      mdns_started = true;
      Serial.print("[wifi] 接続しました IP: ");
      Serial.println(WiFi.localIP());
    }
    return;
  }
  Serial.println("[wifi] 切れています。繋ぎ直す");
  WiFi.reconnect();
}

// --- 昇降部への WebSocket クライアント（/ws/module） ---
// 制御の周期とは別のタスクで動く。hello を送り、arm を 100 ms ごとに送り、
// state を受けたら制御の周期へ渡す。昇降機を動かす命令は送らない（§6）。
WebSocketsClient g_lift_ws;
bool g_lift_hello_sent = false;

void on_lift_ws_event(WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      Serial.println("[lift] 昇降部に繋がりました");
      g_lift_hello_sent = false;
      break;
    case WStype_DISCONNECTED:
      Serial.println("[lift] 昇降部との接続が切れました。繋ぎ直す");
      g_lift_hello_sent = false;
      break;
    case WStype_TEXT: {
      if (payload == nullptr) {
        return;
      }
      // 昇降部の state は画面の指示より長い（kLiftStateTextMax。kFrameMax では切らない）
      LiftArmState state;
      LiftFullState full;
      if (decode_lift_frame(reinterpret_cast<const char*>(payload), length, &state, &full)) {
        set_lift_state(state, full, millis());
      }
      break;
    }
    default:
      break;
  }
}

// 昇降部の居場所。mDNS（hve-lift.local）で引き、引けなければ設定の IP を使う。
void lift_host(char* out, size_t out_size) {
  IPAddress ip;
  if (WiFi.hostByName(ARM_LIFT_HOST, ip)) {
    std::strncpy(out, ip.toString().c_str(), out_size - 1);
  } else if (ARM_LIFT_IP[0] != '\0') {
    std::strncpy(out, ARM_LIFT_IP, out_size - 1);
  } else {
    std::strncpy(out, ARM_LIFT_HOST, out_size - 1);
  }
  out[out_size - 1] = '\0';
}

void lift_client_task(void* /*arg*/) {
  g_lift_ws.onEvent(on_lift_ws_event);
  // 再接続はライブラリに任せる。begin() はホストを決めて 1 回だけ呼び、
  // 以後は loop() を毎周呼ぶ（loop() の中で接続・ハンドシェイク・再接続が進む）。
  g_lift_ws.setReconnectInterval(1000);
  bool begun = false;               // begin() を呼んだか（Wi-Fi が切れたら false に戻す）
  uint32_t begin_ms = 0;            // begin() を呼んだ時刻（ホストを引き直す目安）
  uint32_t last_arm_ms = 0;
  uint32_t last_cmd_ms = 0;  // 昇降部へ hold・goto を送った時刻（ARM_LIFT_CMD_PERIOD_MS ごとに送る §13.2）
  char host[64];
  char text[256];
  while (true) {
    const uint32_t now = millis();
    if (WiFi.status() != WL_CONNECTED) {
      if (begun) {
        g_lift_ws.disconnect();
        begun = false;
        g_lift_hello_sent = false;
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }
    if (!begun) {
      lift_host(host, sizeof(host));
      Serial.printf("[lift] %s:%u の /ws/module に繋ぎに行く\n", host, ARM_LIFT_PORT);
      g_lift_ws.begin(host, ARM_LIFT_PORT, ARM_WS_MODULE_PATH);
      begun = true;
      begin_ms = now;
    } else if (!g_lift_ws.isConnected() && now - begin_ms >= ARM_LIFT_HOST_RETRY_MS) {
      // mDNS で引けた IP が変わる場合に備えて、ホストを引き直して begin() し直す
      lift_host(host, sizeof(host));
      Serial.printf("[lift] 繋がらないので %s:%u で begin() し直す\n", host, ARM_LIFT_PORT);
      g_lift_ws.begin(host, ARM_LIFT_PORT, ARM_WS_MODULE_PATH);
      begin_ms = now;
      g_lift_hello_sent = false;
    }
    // 繋がっていてもいなくても毎周 loop() を呼ぶ（接続を進めるのはここ）
    g_lift_ws.loop();
    if (g_lift_ws.isConnected()) {
      if (!g_lift_hello_sent) {
        const size_t len = encode_hello(text, sizeof(text));
        if (len > 0 && g_lift_ws.sendTXT(text, len)) {
          g_lift_hello_sent = true;
        }
      }
      if (now - last_arm_ms >= ARM_ARM_PERIOD_MS) {
        last_arm_ms = now;
        const size_t len = encode_arm(snapshot_lift().arm_out_to_send, text, sizeof(text));
        if (len > 0) {
          g_lift_ws.sendTXT(text, len);
        }
      }
      // 昇降部への昇降の命令（測定の流れ §13.2）。stop・release はすぐ送り、
      // hold・goto は ARM_LIFT_CMD_PERIOD_MS ごとに送り続ける
      {
        const LiftCmdShared cmds = snapshot_lift_cmd();
        int served = 0;
        for (int i = 0; i < cmds.discrete_count; ++i) {
          const LiftCmd& c = cmds.discrete[i];
          size_t len = 0;
          if (c.kind == LiftCmdKind::HOLD_STOP) {
            len = encode_lift_hold(c.press, "stop", 0, text, sizeof(text));
          } else if (c.kind == LiftCmdKind::RELEASE) {
            len = encode_lift_release(c.press, text, sizeof(text));
          }
          if (len > 0 && g_lift_ws.sendTXT(text, len)) {
            ++served;
          }
        }
        if (served > 0) {
          clear_discrete(served);
        }
        if (cmds.has_continuous && now - last_cmd_ms >= ARM_LIFT_CMD_PERIOD_MS) {
          last_cmd_ms = now;
          const LiftCmd& c = cmds.continuous;
          size_t len = 0;
          if (c.kind == LiftCmdKind::HOLD_DOWN) {
            len = encode_lift_hold(c.press, "down", c.speed, text, sizeof(text));
          } else if (c.kind == LiftCmdKind::GOTO) {
            len = encode_lift_goto(c.press, c.target_mm, c.speed, text, sizeof(text));
          }
          if (len > 0) {
            g_lift_ws.sendTXT(text, len);
          }
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(200);

  g_ui_queue = xQueueCreate(kUiQueueDepth, sizeof(UiMsg));
  g_pc_queue = xQueueCreate(kUiQueueDepth, sizeof(PcMsg));

  g_hal.begin();  // モータは停止から始める

  // 基準合わせの点（NVS への保存・起動時の読み込み。判定は ArmMachine）
  CalPoints cal;
  if (g_hal.load_cal_points(&cal)) {
    g_machine.set_cal_points(cal);
    Serial.println("[cal] 基準合わせの点を NVS から読みました");
  }

  // 付いている機器の構成（§11.1。無い・読めないときは全部オン）
  ArmEquip equip;
  if (g_hal.load_equip(&equip)) {
    g_machine.set_equip(equip);
    Serial.println("[equip] 付いている機器の構成を NVS から読みました");
  }

  start_wifi();

  ws_ui.onEvent(on_ui_ws_event);
  server.addHandler(&ws_ui);
  ws_pc.onEvent(on_pc_ws_event);
  server.addHandler(&ws_pc);
  server.on("/", HTTP_GET, [](AsyncWebServerRequest* request) { serve_web(request, "/"); });
  server.on("/index.html", HTTP_GET,
            [](AsyncWebServerRequest* request) { serve_web(request, "/index.html"); });
  server.on("/app.js", HTTP_GET,
            [](AsyncWebServerRequest* request) { serve_web(request, "/app.js"); });
  server.on("/style.css", HTTP_GET,
            [](AsyncWebServerRequest* request) { serve_web(request, "/style.css"); });
  server.begin();

  xTaskCreate(lift_client_task, "lift_ws", 4096, nullptr, 2, nullptr);
  xTaskCreate(tip_range_task, "tip_range", 3072, nullptr, 1, nullptr);

  Serial.println("[arm] 起動しました");
}

void loop() {
  // 10 ms の制御の周期: 読む → ArmMachine::step() → 出力（判定は arm_core だけ）
  static uint32_t last_control_ms = 0;
  const uint32_t now = millis();
  if (now - last_control_ms < ARM_CONTROL_PERIOD_MS) {
    delay(1);
    return;
  }
  last_control_ms = now;

  const LiftShared lift = snapshot_lift();

  ArmInput in;
  in.now_ms = now;
  in.adc_raw = g_hal.read_adc_raw();
  in.stow_sw_pressed = g_hal.stow_sw_pressed();
  in.deploy_sw_pressed = g_hal.deploy_sw_pressed();
  take_ui(&in.ui);  // 無ければ UiKind::NONE のまま（1 周期に 1 つずつ）
  take_pc(&in.pc);  // 無ければ PcKind::NONE のまま（1 周期に 1 つずつ）
  in.measure_active = g_last_meas.phase != MeasPhase::IDLE;  // 測定の流れの間は
  // ドラムの goto・整備の指示を受けない（§13.2）
  in.have_lift_state = lift.have_state;
  in.lift = lift.state;
  in.lift_state_at_ms = lift.state_at_ms;
  in.tip_moving = g_last_tip.moving;  // 先端が動いている間はドラムの指示を受けない（§12.2）
  const bool tip_contact = g_hal.tip_contact_pressed();

  const ArmOutput out = g_machine.step(in);
  g_hal.motor_set(out.duty);
  set_arm_out_to_send(out.lift_out);

  // 先端の手動操作（§12。ArmMachine のあとに同じ周期で呼ぶ。本番と同じ順）
  TipInput tip_in;
  tip_in.now_ms = now;
  tip_in.ui = in.ui;
  tip_in.contact_pressed = tip_contact;
  tip_in.equip = out.equip;
  tip_in.arm_state = out.state;
  tip_in.drum_duty = out.duty;
  // 測定の流れの間は画面からの寸動を受けず、前回の流れの指示で動く（§13.2）
  tip_in.measure_active = g_last_meas.phase != MeasPhase::IDLE;
  tip_in.measure_dir = g_last_meas.tip_dir;
  tip_in.steps_elapsed = g_hal.take_tip_step_delta();
  g_last_tip = g_tip.step(tip_in);
  g_hal.set_tip_dir(g_last_tip.dir);
  set_tip_range_enabled(out.equip.tip_range);
  const TipRangeShared tip_range = snapshot_tip_range();

  // 測定の流れ（§13.2。TipMachine のあとに同じ周期で呼ぶ。本番と同じ順）
  MeasureInput meas_in;
  meas_in.now_ms = now;
  meas_in.pc = in.pc;
  meas_in.ui = in.ui;
  meas_in.pc_link = out.pc_link;
  meas_in.arm_state = out.state;
  meas_in.deployed = out.deployed;
  meas_in.meas_ready = out.meas_ready;
  // WAIVER(demo): W-3 当てずに止める特例（§14.1。判定は arm_core の受け渡しだけ）
  meas_in.meas_touch = out.meas_touch;
  meas_in.tip_moving = g_last_tip.moving;
  meas_in.tip_steps = g_last_tip.steps;
  meas_in.tip_range_valid = tip_range.valid;
  meas_in.tip_range_mm = tip_range.mm;
  meas_in.contact_pressed = tip_contact;
  meas_in.have_lift_state = lift.have_state;
  meas_in.lift = lift.full;
  meas_in.lift_state_at_ms = lift.state_at_ms;
  g_last_meas = g_meas.step(meas_in);
  for (int i = 0; i < g_last_meas.cmd_count; ++i) {
    post_lift_cmd(g_last_meas.cmds[i]);  // 昇降部へ送る命令（判定はしない）
  }

  // 警告の音の頼み（§16.3。制御の周期のあと。鳴る・鳴らないで動きは変えない）
  poll_warn(out.warn_on, now);

  // ファームのネットワーク経由の更新（§15.4）。制御の周期のあと、直前の周期の
  // ArmOutput・TipOutput・g_meas.active() で更新してよいときだけ ArduinoOTA を回す。
  // 呼ばなければ招待に答えないので、動いている最中に書くと PC 側は断られる
  if (!g_updating && ota_allowed(out, g_last_tip, g_meas.active())) {
    ArduinoOTA.handle();
  }

  // 基準合わせの点が変わったら NVS に保存する（保存の判定はしない）
  static CalPoints saved_cal;
  static bool saved_cal_valid = false;
  const CalPoints& cal = g_machine.cal_points();
  if (!saved_cal_valid || cal.has_stow != saved_cal.has_stow ||
      cal.has_level != saved_cal.has_level || cal.stow_adc != saved_cal.stow_adc ||
      cal.level_adc != saved_cal.level_adc || cal.stow_angle_deg != saved_cal.stow_angle_deg) {
    saved_cal = cal;
    saved_cal_valid = true;
    if (!g_hal.save_cal_points(saved_cal)) {
      Serial.println("[cal] 基準合わせの点を NVS に書けませんでした");
    }
  }

  // 付いている機器の構成が変わったら NVS に保存する（受けたら保存 §11.2）
  static ArmEquip saved_equip;
  static bool saved_equip_valid = false;
  if (!saved_equip_valid) {
    // 起動直後は保存済みの値なので書かない
    saved_equip = g_machine.equip();
    saved_equip_valid = true;
  } else if (arm_equip_to_bits(g_machine.equip()) != arm_equip_to_bits(saved_equip)) {
    saved_equip = g_machine.equip();
    if (!g_hal.save_equip(saved_equip)) {
      Serial.println("[equip] 付いている機器の構成を NVS に書けませんでした");
    }
  }

  // 状態を 100 ms ごとに画面へ配信する（§5 の最後の段落の項目）
  static uint32_t last_state_ms = 0;
  if (now - last_state_ms >= ARM_UI_STATE_PERIOD_MS) {
    last_state_ms = now;
    if (ws_ui.count() > 0 || ws_pc.count() > 0) {
      // 画面（/ws/ui）か本システム（/ws/pc）のどちらかが繋がっていれば配信する
      UiState state;
      state.state = arm_state_name(out.state);
      state.angle_deg = out.angle_deg;
      state.angle_valid = out.angle_valid;
      state.adc_raw = in.adc_raw;
      state.stow_sw = in.stow_sw_pressed;
      state.deploy_sw = in.deploy_sw_pressed;
      state.duty = out.duty;
      state.reason = fault_reason_name(out.reason);
      state.seq = out.seq;
      state.calibrated = out.calibrated;
      state.lift_link = lift.have_state ? lift.state.link : ArmTri::NUL;
      state.lift_out = lift.have_state ? lift.state.out : ArmTri::NUL;
      // 昇降機の高さ（画面の図に出すだけ §5.1）。古い値は出さない
      state.lift_height_valid = lift.have_state && lift.full.has_height && lift.full.height_ok &&
                                now - lift.state_at_ms <= ARM_LIFT_STATE_TIMEOUT_MS;
      state.lift_height_mm = lift.full.height_mm;
      state.precheck_failed = out.precheck_failed;
      state.equip = out.equip;
      state.equip_full = out.equip_full;
      state.equip_rejected = out.equip_rejected;
      state.tip_dir =
          g_last_tip.moving ? (g_last_tip.dir == g_cfg.tip_dir_down ? "down" : "up") : nullptr;
      state.tip_steps = g_last_tip.steps;
      state.tip_contact_valid = out.equip.tip_contact;
      state.tip_contact = tip_contact;
      state.tip_range_valid = tip_range.valid;
      state.tip_range_mm = tip_range.mm;
      // 本システムとの口（§13.1）。画面にも同じものを送る
      state.stowed = out.stowed;
      state.deployed = out.deployed;
      state.pc_link = out.pc_link;
      state.meas_ready = out.meas_ready;
      state.meas_touch = out.meas_touch;
      state.stow_confirm_wait = out.stow_confirm_wait;
      state.stow_confirmed = out.stow_confirmed;
      state.stow_confirm_rejected = out.stow_confirm_rejected;
      state.meas_phase = meas_phase_name(g_last_meas.phase);
      state.meas_result =
          g_last_meas.result == MeasResult::NONE ? nullptr : meas_result_name(g_last_meas.result);
      state.meas_reason = g_last_meas.reason;
      state.meas_start_height_mm = g_last_meas.start_height_mm;
      state.meas_lowered_mm = g_last_meas.lowered_mm;
      state.meas_tip_steps = g_last_meas.tip_steps;
      state.meas_id = g_last_meas.id;
      state.meas_tip_clear = g_last_meas.tip_clear;
      state.meas_touched_valid = g_last_meas.touched >= 0;
      state.meas_touched = g_last_meas.touched > 0;
      state.warn_on = out.warn_on;
      state.warn_preroll = out.warn_preroll;
      state.warn_audible = g_warn.audible(now);
      const std::string warn_reason = g_warn.reason(now);  // encode_ui_state の間だけ生きる
      state.warn_reason = warn_reason.c_str();
      static char text[kUiStateTextMax];  // loop() からしか使わない
      const size_t len = encode_ui_state(state, text, sizeof(text));
      if (len > 0) {
        ws_ui.textAll(text, len);
        ws_pc.textAll(text, len);  // 本システムにも同じ状態を送る（§13.1）
      }
    }
  }

  poll_wifi(now);
  ws_ui.cleanupClients();
  ws_pc.cleanupClients();
}
