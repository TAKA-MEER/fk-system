// 仮の画面のページ側（WP-WIT-04）。DOM と WebSocket を使う薄い配線だけここに置き、
// 判定に関わる所は下の純関数に分ける（Node の試験 app.test.js で縛る）。
'use strict';

// 既定値を欄に入れるのは最初の 1 回だけ（0.5 秒ごとの更新では入れ直さない）。
function shouldApplyDefaults(applied) {
  return !applied;
}

// 在席は前面にある間だけ送る。
function shouldSendPresence(visibilityState) {
  return visibilityState === 'visible';
}

// WebSocket が閉じたら 1 秒後につなぎ直す。
function nextReconnectMs() {
  return 1000;
}

// rosbridge のポートは defaults.th_rosbridge_port（無ければ 9090）。
function resolveRosbridgePort(defaults) {
  if (defaults && typeof defaults.th_rosbridge_port === 'number' &&
      isFinite(defaults.th_rosbridge_port)) {
    return defaults.th_rosbridge_port;
  }
  return 9090;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    shouldApplyDefaults, shouldSendPresence, nextReconnectMs, resolveRosbridgePort
  };
}

if (typeof document !== 'undefined' && typeof window !== 'undefined') {
  (function () {
    var box = document.getElementById('lines');
    var defaultsApplied = false;
    var rosbridgePort = 9090;
    var presenceStarted = false;
    var presenceTimer = null;

    function post(path, body) {
      return fetch(path, {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify(body || {})
      });
    }

    function connectPresence() {
      var clientId = 'fk-' + Math.random().toString(36).slice(2, 10);
      var ws = new WebSocket('ws://' + window.location.hostname + ':' + rosbridgePort);
      ws.onopen = function () {
        ws.send(JSON.stringify({
          op: 'advertise', topic: '/ui/active_screen', type: 'th_system_msgs/ActiveScreen'
        }));
        presenceTimer = setInterval(function () {
          if (!shouldSendPresence(document.visibilityState)) {
            return;
          }
          var now = Date.now();
          ws.send(JSON.stringify({
            op: 'publish', topic: '/ui/active_screen',
            msg: {
              header: {stamp: {sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1000000}},
              screen_id: 'S-21', client_id: clientId, interacting: true,
              last_input: {sec: Math.floor(now / 1000), nanosec: (now % 1000) * 1000000}
            }
          }));
        }, 500);
      };
      ws.onclose = function () {
        if (presenceTimer !== null) {
          clearInterval(presenceTimer);
          presenceTimer = null;
        }
        setTimeout(connectPresence, nextReconnectMs());
      };
    }

    function refresh() {
      fetch('/api/witness').then(function (r) { return r.json(); }).then(function (data) {
        var v = data.view;
        var defaults = data.defaults || {};
        rosbridgePort = resolveRosbridgePort(defaults);
        // 昇降機を上げる高さは既定が無い（DetailedDesign-witness.md §5）。入力欄は空のまま（毎回入れる）。
        if (shouldApplyDefaults(defaultsApplied)) {
          document.getElementById('rangeTarget').value = defaults.witness_range_target_mm;
          document.getElementById('lowerMax').value = defaults.witness_lower_max_mm;
          defaultsApplied = true;
        }
        if (!presenceStarted) {
          presenceStarted = true;
          connectPresence();
        }
        var html = witnessLines(v).join('\n');
        box.textContent = html;
        document.getElementById('stowConfirmBox').style.display =
          stowConfirmVisible(v) ? 'block' : 'none';
      });
    }

    document.getElementById('startBtn').addEventListener('click', function () {
      post('/api/witness/start', {
        raise_height_mm: parseFloat(document.getElementById('raiseHeight').value),
        range_target_mm: parseFloat(document.getElementById('rangeTarget').value),
        lower_max_mm: parseFloat(document.getElementById('lowerMax').value)
      }).then(refresh);
    });
    document.getElementById('stopBtn').addEventListener('click', function () {
      post('/api/witness/stop').then(refresh);
    });
    document.getElementById('continueBtn').addEventListener('click', function () {
      post('/api/witness/continue').then(refresh);
    });
    document.getElementById('abortBtn').addEventListener('click', function () {
      post('/api/witness/abort').then(refresh);
    });
    document.getElementById('stowConfirmBtn').addEventListener('click', function () {
      post('/api/witness/stow_confirm').then(refresh);
    });

    // 在席（DetailedDesign-witness.md §4、th §4）：前面にある間だけ /ui/active_screen を 2 Hz で送る。
    // 送らないと th は使用中 0 台で速度上限が停止になり、旋回が動かない。

    refresh();
    setInterval(refresh, 500);
  })();
}
