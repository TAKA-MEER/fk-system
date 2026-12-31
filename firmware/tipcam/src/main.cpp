#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_timer.h>
#include <ESPmDNS.h>
#include <WiFi.h>

#include <cstdio>
#include <cstring>

#include "tipcam_core.h"
#include "config.h"

// secrets.h が無くてもビルドが通るようにする。無ければ Wi-Fi には繋がない。
#if __has_include("secrets.h")
#include "secrets.h"
#define TIPCAM_HAVE_SECRETS 1
#else
#define TIPCAM_HAVE_SECRETS 0
#endif

namespace {

const char* INDEX_HTML = R"html(
<!DOCTYPE html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>先端カメラの試し撮り</title>
<style>
body{font-family:sans-serif;background:#0b0c10;color:#c5c6c7;margin:0;padding:10px}
#ctrl{margin-bottom:8px}
label{display:inline-block;margin-right:12px;cursor:pointer}
button{font-size:1rem;padding:6px 12px;cursor:pointer}
button:disabled{opacity:0.5}
#msg{margin:6px 0;font-weight:bold;min-height:1.2em}
#box{display:inline-block;background:#000;border:1px solid #444;text-align:center;overflow:auto;max-width:100vw;max-height:70vh}
img{display:block;margin:auto;max-width:100%;height:auto}
img.natural{width:auto;height:auto;max-width:none}
img.stale{opacity:0.5}
#state{font-size:0.9rem;color:#88abff;margin-top:8px;min-height:1.2em}
select{font-size:0.9rem}
</style>
</head>
<body>
<h2>先端カメラの試し撮り</h2>
<div id="ctrl">
<label><input type="checkbox" id="cont"> 連続（前の画像を受け取ってから約 1 秒後に次の 1 枚を撮る）</label>
<button id="snap">撮る</button>
<button id="save">保存（いま表示している画像）</button>
</div>
<div style="margin:8px 0">
<label>解像度:
<select id="fs"><option value="uxga" selected>UXGA (1600x1200)</option><option value="svga">SVGA (800x600)</option></select>
</label>
<label>品質:
<select id="q"></select>
</label>
</div>
<div id="msg"></div>
<div id="box"><img id="img" src="" alt=""></div>
<div><label><input type="checkbox" id="nat"> 等倍で表示（外すと画面いっぱいに収める）</label></div>
<div id="state">状態を読み込んでいます</div>
<script>
const img = document.getElementById('img');
const msg = document.getElementById('msg');
let currentUrl = null;
let contRunning = false;
let contTimer = null;
let contGen = 0;
let lastOk = null;       // 最後に撮れた画像を受け取った時刻
let chain = Promise.resolve();  // 撮影・設定の頼みを並べる一本の列

function setMsg(text) { msg.textContent = text; }

function pad2(n) { return String(n).padStart(2, '0'); }

function padHMS(d) { return pad2(d.getHours()) + ':' + pad2(d.getMinutes()) + ':' + pad2(d.getSeconds()); }

// 頼みを一本の Promise の列に並べる（postControl と captureOnce が重ならない）
function enqueue(fn) {
  const p = chain.then(fn);
  chain = p.catch(() => undefined);
  return p;
}

function failCapture(suffix) {
  msg.style.color = '#ff6b6b';
  if (currentUrl) {
    img.classList.add('stale');
    setMsg('撮れませんでした。表示しているのは ' + padHMS(lastOk) + ' の画像です');
  } else {
    setMsg('撮れませんでした' + (suffix ? '（' + suffix + '）' : ''));
  }
}

async function captureOnce() {
  try {
    const res = await fetch('/capture', {cache: 'no-store'});
    if (!res.ok) {
      failCapture('' + res.status);
      return;
    }
    const w = res.headers.get('X-Frame-Width');
    const h = res.headers.get('X-Frame-Height');
    const age = res.headers.get('X-Frame-Age-Ms');
    const blob = await res.blob();
    if (currentUrl) URL.revokeObjectURL(currentUrl);
    currentUrl = URL.createObjectURL(blob);
    img.src = currentUrl;
    img.classList.remove('stale');
    lastOk = new Date();
    msg.style.color = '';
    if (w && h) setMsg('取得 ' + w + 'x' + h + (age ? ' age=' + age + 'ms' : ''));
    else setMsg('取得しました');
  } catch (e) {
    failCapture('通信エラー');
  }
}

document.getElementById('snap').addEventListener('click', () => { enqueue(captureOnce); });

document.getElementById('save').addEventListener('click', () => {
  if (!currentUrl) { setMsg('保存する画像がありません'); return; }
  const d = lastOk ? lastOk : new Date();
  const name = 'tipcam-' +
    d.getFullYear() + pad2(d.getMonth() + 1) + pad2(d.getDate()) + '-' +
    pad2(d.getHours()) + pad2(d.getMinutes()) + pad2(d.getSeconds()) + '.jpg';
  const a = document.createElement('a');
  a.href = currentUrl;
  a.download = name;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
});

document.getElementById('nat').addEventListener('change', (e) => {
  img.classList.toggle('natural', e.target.checked);
});

document.getElementById('cont').addEventListener('change', (e) => {
  contRunning = e.target.checked;
  if (contTimer) { clearTimeout(contTimer); contTimer = null; }
  if (!contRunning) { contGen++; return; }
  loopCont();
});

function loopCont() {
  if (!contRunning) return;
  const gen = ++contGen;
  enqueue(captureOnce).then(() => {
    if (gen !== contGen) return;
    contTimer = setTimeout(loopCont, 1000);
  });
}

// カメラで効いている値（設定の成功と /status から）。失敗したら選択をこれへ戻す
const applied = {framesize: 'uxga', quality: '10'};
let pendingControl = 0;

async function postControl(param, value, selectEl) {
  pendingControl++;
  try {
    const res = await enqueue(() => fetch('/control?' + param + '=' + encodeURIComponent(value)));
    if (!res.ok) {
      selectEl.value = applied[param];
      msg.style.color = '#ff6b6b';
      setMsg('設定失敗（' + res.status + '）');
    } else {
      applied[param] = value;
    }
  } catch (e) {
    selectEl.value = applied[param];
    msg.style.color = '#ff6b6b';
    setMsg('設定失敗（通信エラー）');
  } finally {
    pendingControl--;
  }
}

document.getElementById('fs').addEventListener('change', (e) => postControl('framesize', e.target.value, e.target));
document.getElementById('q').addEventListener('change', (e) => postControl('quality', e.target.value, e.target));

(async function () {
  const sel = document.getElementById('q');
  for (let v = 4; v <= 63; v++) {
    const o = document.createElement('option');
    o.value = v;
    o.textContent = v;
    if (v === 10) o.selected = true;
    sel.appendChild(o);
  }
})();

async function pollStatus() {
  try {
    const res = await fetch('/status');
    const j = await res.json();
    if (pendingControl === 0) {
      applied.framesize = j.framesize;
      applied.quality = String(j.quality);
      const fs = document.getElementById('fs');
      const q = document.getElementById('q');
      if (document.activeElement !== fs) fs.value = applied.framesize;
      if (document.activeElement !== q) q.value = applied.quality;
    }
    document.getElementById('state').textContent =
      '状態: ' + JSON.stringify(j);
  } catch (e) {
    document.getElementById('state').textContent = '状態: 読めません';
  }
  setTimeout(pollStatus, 2000);
}
pollStatus();
</script>
</body>
</html>
)html";

httpd_handle_t g_server = nullptr;
sensor_t* g_sensor = nullptr;
framesize_t g_framesize = FRAMESIZE_UXGA;
int g_quality = TIPCAM_JPEG_QUALITY;
const unsigned long TIPCAM_WIFI_RECONNECT_MS = 20000;  // WiFi.begin の時刻から 20 秒ごと

bool g_wifi_connected_reported = false;
bool g_wifi_ever_connected = false;
bool g_mdns_started = false;
unsigned long g_wifi_begin_ms = 0;

void wifi_start() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
#if TIPCAM_HAVE_SECRETS
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  g_wifi_begin_ms = millis();
  Serial.print("Wi-Fi 接続中 ");
  Serial.print(WIFI_SSID);
  Serial.println(" ...");
#else
  Serial.println("secrets.h が無いので Wi-Fi には繋がありません");
#endif
}

void wifi_maintain() {
#if TIPCAM_HAVE_SECRETS
  if (WiFi.status() != WL_CONNECTED) {
    g_wifi_connected_reported = false;
    static unsigned long last = 0;
    unsigned long now = millis();
    if (last == 0) {
      last = g_wifi_begin_ms;
    }
    if (now - last > TIPCAM_WIFI_RECONNECT_MS) {
      if (g_wifi_ever_connected) {
        Serial.println("Wi-Fi が切れたので再接続します");
      }
      WiFi.reconnect();
      last = now;
    }
  } else if (!g_wifi_connected_reported) {
    g_wifi_connected_reported = true;
    g_wifi_ever_connected = true;
    Serial.print("Wi-Fi 接続完了 IP: ");
    Serial.println(WiFi.localIP());
    if (!g_mdns_started) {
      g_mdns_started = true;
      if (!MDNS.begin(TIPCAM_HOSTNAME)) {
        Serial.println("mDNS を開始できませんでした");
      }
    }
  }
#endif
}

esp_err_t index_handler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, INDEX_HTML, strlen(INDEX_HTML));
}

esp_err_t status_handler(httpd_req_t* req) {
  char buf[256];
  int n = snprintf(buf, sizeof(buf),
    "{\"framesize\":\"%s\",\"quality\":%d,\"rssi\":%d,\"heap\":%u,\"psram\":%u,\"uptime_ms\":%lld}",
    g_framesize == FRAMESIZE_UXGA ? "uxga" : "svga",
    g_quality,
    WiFi.RSSI(),
    (unsigned int)ESP.getFreeHeap(),
    (unsigned int)ESP.getFreePsram(),
    (long long)esp_timer_get_time() / 1000LL);
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, buf, (size_t)n);
}

esp_err_t capture_handler(httpd_req_t* req) {
  int64_t request_us = esp_timer_get_time();
  int tried = 0;
  for (;;) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb == nullptr) {
      const char* body = "503: フレームバッファを取得できません\n";
      httpd_resp_set_status(req, "503 Service Unavailable");
      httpd_resp_set_type(req, "text/plain; charset=utf-8");
      httpd_resp_send(req, body, strlen(body));
      return ESP_OK;
    }
    ++tried;
    int64_t fb_us = (int64_t)fb->timestamp.tv_sec * 1000000LL + fb->timestamp.tv_usec;
    tipcam::FrameVerdict v = tipcam::judge_frame(fb_us, request_us, tried, TIPCAM_FRESH_TRY_MAX);
    if (v == tipcam::FrameVerdict::GiveUp) {
      esp_camera_fb_return(fb);
      const char* body = "503: 新しいフレームが得られません\n";
      httpd_resp_set_status(req, "503 Service Unavailable");
      httpd_resp_set_type(req, "text/plain; charset=utf-8");
      httpd_resp_send(req, body, strlen(body));
      return ESP_OK;
    }
    if (v == tipcam::FrameVerdict::Discard) {
      esp_camera_fb_return(fb);
      continue;
    }
    char width[16];
    char height[16];
    char age[16];
    snprintf(width, sizeof(width), "%d", (int)fb->width);
    snprintf(height, sizeof(height), "%d", (int)fb->height);
    snprintf(age, sizeof(age), "%lld", (long long)((fb_us - request_us) / 1000LL));
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Frame-Width", width);
    httpd_resp_set_hdr(req, "X-Frame-Height", height);
    httpd_resp_set_hdr(req, "X-Frame-Age-Ms", age);
    esp_err_t err = httpd_resp_send(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (err != ESP_OK) {
      Serial.println("/capture: 送信に失敗しました");
    }
    return ESP_OK;
  }
}

esp_err_t control_handler(httpd_req_t* req) {
  char query[128];
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
    const char* body = "400: クエリを読めません\n";
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, body, strlen(body));
    return ESP_OK;
  }
  char fs[16] = {0};
  char qv[16] = {0};
  bool have_fs = httpd_query_key_value(query, "framesize", fs, sizeof(fs)) == ESP_OK;
  bool have_q = httpd_query_key_value(query, "quality", qv, sizeof(qv)) == ESP_OK;
  if (have_fs == have_q) {
    const char* body = "400: framesize か quality のどちらか片方を指定してください\n";
    httpd_resp_set_status(req, "400 Bad Request");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, body, strlen(body));
    return ESP_OK;
  }
  if (g_sensor == nullptr) {
    const char* body = "500: センサが取得できません\n";
    httpd_resp_set_status(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, body, strlen(body));
    return ESP_OK;
  }
  int r = -1;
  if (have_fs) {
    tipcam::FrameSize fs_size;
    if (!tipcam::parse_framesize(fs, fs_size)) {
      const char* body = "400: framesize は svga か uxga\n";
      httpd_resp_set_status(req, "400 Bad Request");
      httpd_resp_set_type(req, "text/plain; charset=utf-8");
      httpd_resp_send(req, body, strlen(body));
      return ESP_OK;
    }
    framesize_t fs_val = fs_size == tipcam::FrameSize::Svga ? FRAMESIZE_SVGA : FRAMESIZE_UXGA;
    r = g_sensor->set_framesize(g_sensor, fs_val);
    if (r == ESP_OK) g_framesize = fs_val;
  } else {
    int q;
    if (!tipcam::parse_quality(qv, q)) {
      const char* body = "400: quality は 4..63 の整数で指定してください\n";
      httpd_resp_set_status(req, "400 Bad Request");
      httpd_resp_set_type(req, "text/plain; charset=utf-8");
      httpd_resp_send(req, body, strlen(body));
      return ESP_OK;
    }
    r = g_sensor->set_quality(g_sensor, q);
    if (r == ESP_OK) g_quality = q;
  }
  if (r != ESP_OK) {
    const char* body = "500: センサの設定に失敗しました\n";
    httpd_resp_set_status(req, "500 Internal Server Error");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_send(req, body, strlen(body));
    return ESP_OK;
  }
  httpd_resp_set_status(req, "204 No Content");
  return httpd_resp_send(req, NULL, 0);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  Serial.println("先端カメラ（試し撮り）を起動します");

  if (!psramFound()) {
    Serial.println("PSRAM が見つかりません。5 秒後に再起動します");
    delay(5000);
    ESP.restart();
  }

  camera_config_t config = {};
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.xclk_freq_hz = TIPCAM_XCLK_HZ;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_UXGA;
  config.jpeg_quality = TIPCAM_JPEG_QUALITY;
  config.fb_count = TIPCAM_FB_COUNT;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_LATEST;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.print("カメラ初期化に失敗しました: ");
    Serial.println(err);
    Serial.println("PSRAM かカメラを確かめて、5 秒後に再起動します");
    delay(5000);
    ESP.restart();
  }

  g_sensor = esp_camera_sensor_get();
  if (g_sensor != nullptr) {
    g_sensor->set_vflip(g_sensor, 1);
  }

  wifi_start();

  httpd_config_t http_config = HTTPD_DEFAULT_CONFIG();
  http_config.server_port = 80;
  httpd_uri_t uris[] = {
    { "/", HTTP_GET, index_handler, nullptr },
    { "/capture", HTTP_GET, capture_handler, nullptr },
    { "/control", HTTP_GET, control_handler, nullptr },
    { "/status", HTTP_GET, status_handler, nullptr },
  };
  if (httpd_start(&g_server, &http_config) != ESP_OK) {
    Serial.println("HTTP サーバを開始できませんでした");
  } else {
    for (httpd_uri_t& u : uris) {
      httpd_register_uri_handler(g_server, &u);
    }
    Serial.println("HTTP サーバをポート 80 で開始しました（/ /capture /control /status）");
  }

  Serial.println("準備完了");
}

void loop() {
  wifi_maintain();
  delay(10);
}
