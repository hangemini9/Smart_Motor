"""
Web 调试面板 — 手机/笔电浏览器访问 http://<jetson_ip>:8080

提供:
- /            HTML 单页, 自动刷新车体状态/点云
- /status.json 实时状态 JSON (位姿/速度/模式/计数)
- /cloud.json  抽稀点云 (用于浏览器画图)
- /obstacles.json  F2 累积障碍 (场地帧)
- /obstacles.csv   下载 CSV
- /cmd?c=<cmd>     发一条 REPL 命令 (与终端 REPL 等效)

只用 stdlib (http.server) , 不引入 flask 等依赖.
"""
import csv
import io
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import config as cfg
from debug_controller import controller
from logger import get_logger

logger = get_logger(__name__)


HTML_PAGE = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Robot Debug Dashboard</title>
<style>
body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
       margin: 0; padding: 8px; background: #111; color: #ddd; }
.row { display:flex; flex-wrap:wrap; gap:8px; }
.card { background:#1d1d22; border:1px solid #333; border-radius:6px;
        padding:8px 12px; flex:1; min-width:200px; }
.card h3 { margin: 0 0 6px 0; font-size: 12px; color: #999;
           text-transform: uppercase; letter-spacing: 1px; }
.big { font-size: 22px; font-weight: bold; color: #fff; }
canvas { background:#000; border-radius:6px; width:100%; max-width:480px;
         display:block; }
table { width:100%; font-size:13px; border-collapse: collapse; }
td, th { padding:4px 8px; border-bottom:1px solid #333; text-align:left; }
.cmd { display:flex; gap:4px; }
.cmd input { flex:1; padding:6px; background:#000; color:#fff;
             border:1px solid #444; border-radius:4px; }
.cmd button { padding:6px 12px; background:#284; color:#fff;
              border:none; border-radius:4px; cursor:pointer; }
.bad { color:#f44; } .ok { color:#4f4; } .warn { color:#fa4; }
.btn-row button { padding:6px 8px; margin:2px; background:#345;
                  color:#fff; border:none; border-radius:4px;
                  cursor:pointer; font-size:12px; }
.btn-row button:hover { background:#456; }
</style>
</head>
<body>
<h2 style="margin:4px 0">Robot Debug · <span id="ip"></span></h2>

<div class="row">
  <div class="card">
    <h3>位姿</h3>
    <div class="big" id="pose">--</div>
  </div>
  <div class="card">
    <h3>速度指令 (经 cap)</h3>
    <div class="big" id="vw">--</div>
    <div style="font-size:11px;color:#888" id="vw_raw"></div>
  </div>
  <div class="card">
    <h3>状态</h3>
    <div id="state_text"></div>
  </div>
</div>

<div class="row" style="margin-top:8px">
  <div class="card" style="flex:2;">
    <h3>2D 扫描 (车体帧)</h3>
    <canvas id="scan" width="480" height="480"></canvas>
  </div>
  <div class="card" style="flex:1; min-width:240px;">
    <h3>F2 已记录障碍 (场地帧)</h3>
    <table id="obs_tbl">
      <thead><tr><th>#</th><th>x(mm)</th><th>y(mm)</th><th>r</th><th>hits</th></tr></thead>
      <tbody></tbody>
    </table>
    <a href="/obstacles.csv" style="color:#4af">下载 CSV</a>
  </div>
</div>

<div class="row" style="margin-top:8px">
  <div class="card">
    <h3>快捷指令</h3>
    <div class="btn-row">
      <button onclick="send('f1')">f1</button>
      <button onclick="send('f2')">f2</button>
      <button onclick="send('f3')">f3</button>
      <button onclick="send('stop')">stop</button>
      <button onclick="send('manual')">manual</button>
      <button onclick="send('auto')">auto</button>
      <button onclick="send('dry on')">dry on</button>
      <button onclick="send('dry off')">dry off</button>
      <button onclick="send('cap 50')">cap 50</button>
      <button onclick="send('cap 80')">cap 80</button>
      <button onclick="send('cap off')">cap off</button>
      <button onclick="send('trace on')">trace on</button>
      <button onclick="send('trace off')">trace off</button>
    </div>
  </div>
  <div class="card">
    <h3>自定义命令</h3>
    <div class="cmd">
      <input id="cmd_in" placeholder="例: cap 100  /  f 80  /  rot 90" />
      <button onclick="sendInput()">发送</button>
    </div>
    <div id="cmd_resp" style="margin-top:6px;font-size:12px;color:#888"></div>
  </div>
</div>

<script>
const $ = id => document.getElementById(id);
document.getElementById('ip').textContent = location.host;

async function send(cmd) {
  const r = await fetch('/cmd?c=' + encodeURIComponent(cmd));
  $('cmd_resp').textContent = '> ' + cmd + '  → ' + r.status;
}
function sendInput() {
  const v = $('cmd_in').value.trim();
  if (v) { send(v); $('cmd_in').value=''; }
}
$('cmd_in').addEventListener('keydown', e => { if (e.key === 'Enter') sendInput(); });

const RANGE = 2500;       // mm, 画布显示半径
const cv = $('scan');
const ctx = cv.getContext('2d');

function drawScan(cloud, obsField, pose) {
  const W = cv.width, H = cv.height;
  ctx.fillStyle = '#000'; ctx.fillRect(0,0,W,H);
  // 网格
  ctx.strokeStyle = '#222';
  for (let i=1; i<5; i++) {
    ctx.beginPath();
    ctx.arc(W/2, H/2, (W/2)*(i/5), 0, Math.PI*2);
    ctx.stroke();
  }
  // 车头朝向 (+X 朝上)
  ctx.strokeStyle = '#f44';
  ctx.beginPath();
  ctx.moveTo(W/2, H/2); ctx.lineTo(W/2, H/2 - 30); ctx.stroke();

  // 点云
  ctx.fillStyle = '#4af';
  for (const p of cloud) {
    // p = [x_mm, y_mm], 车体帧, +X 前 +Y 左
    // 画到 canvas: +X 画屏向上 (-Y_canvas), +Y 画屏向左 (-X_canvas)
    const px = W/2 - p[1] * (W/2) / RANGE;
    const py = H/2 - p[0] * (H/2) / RANGE;
    ctx.fillRect(px-1, py-1, 2, 2);
  }
  // 场地障碍
  ctx.strokeStyle = '#4f4';
  for (const o of obsField) {
    // 场地帧 → 车体帧近似: 车在 (pose_x, pose_y, yaw)
    const dx = o[0] - pose[0], dy = o[1] - pose[1];
    const c = Math.cos(-pose[2]*Math.PI/180), s = Math.sin(-pose[2]*Math.PI/180);
    const xb = c*dx - s*dy, yb = s*dx + c*dy;
    const px = W/2 - yb*(W/2)/RANGE;
    const py = H/2 - xb*(H/2)/RANGE;
    const r = (o[2]/RANGE) * (W/2);
    ctx.beginPath(); ctx.arc(px, py, r, 0, Math.PI*2); ctx.stroke();
  }
}

let lastTs = 0;
async function tick() {
  try {
    const r = await fetch('/status.json');
    const s = await r.json();
    if (s.ts == lastTs) return; lastTs = s.ts;
    $('pose').textContent =
      s.pose[0].toFixed(0) + ',' + s.pose[1].toFixed(0) + ' / ' + s.pose[2].toFixed(1) + '°';
    $('vw').textContent = 'v=' + s.v_cmd + '  w=' + s.w_cmd;
    $('vw_raw').textContent = '算法请求: v=' + s.v_raw + '  w=' + s.w_raw
      + (s.dry_run ? '  · DRY-RUN' : '')
      + (s.cap != null ? '  · cap=' + s.cap : '');
    let st = '';
    st += '<table><tr><td>mode</td><td>' + s.mode + '</td></tr>';
    st += '<tr><td>planner</td><td>' + s.planner + '</td></tr>';
    st += '<tr><td>manual</td><td>' + (s.manual_mode?'<span class="warn">ON</span>':'off') + '</td></tr>';
    st += '<tr><td>front_min</td><td>' + s.front_min_mm.toFixed(0) + ' mm</td></tr>';
    st += '<tr><td>LiDAR pkts</td><td>' + s.lidar_packets + '</td></tr>';
    st += '<tr><td>S frames</td><td>' + s.s_frames + '</td></tr></table>';
    $('state_text').innerHTML = st;
    drawScan(s.cloud_xy_mm, s.obstacles_field_mm, s.pose);
    // 障碍表
    let tbody = '';
    s.obstacles_field_mm.forEach((o, i) => {
      tbody += '<tr><td>' + i + '</td><td>' + o[0] + '</td><td>' + o[1]
        + '</td><td>' + o[2] + '</td><td>' + o[3] + '</td></tr>';
    });
    $('obs_tbl').querySelector('tbody').innerHTML = tbody;
  } catch(e) {}
}
setInterval(tick, 300);
tick();
</script>
</body></html>
"""


class _Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        # 静音默认 stdout 日志, 改走 logging
        logger.debug("HTTP " + fmt, *args)

    def _ok(self, body: bytes, ctype: str):
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        url = urlparse(self.path)
        path = url.path

        if path == '/' or path == '/index.html':
            self._ok(HTML_PAGE.encode('utf-8'), 'text/html; charset=utf-8')
            return

        if path == '/status.json':
            self._ok(json.dumps(controller.get_live_snapshot()).encode('utf-8'),
                     'application/json')
            return

        if path == '/cloud.json':
            self._ok(json.dumps(controller.get_live_snapshot()
                                .get('cloud_xy_mm', [])).encode('utf-8'),
                     'application/json')
            return

        if path == '/obstacles.json':
            self._ok(json.dumps(controller.get_live_snapshot()
                                .get('obstacles_field_mm', [])).encode('utf-8'),
                     'application/json')
            return

        if path == '/obstacles.csv':
            buf = io.StringIO()
            w = csv.writer(buf)
            w.writerow(['id', 'x_mm', 'y_mm', 'radius_mm', 'hits'])
            for i, o in enumerate(controller.get_live_snapshot()
                                  .get('obstacles_field_mm', [])):
                w.writerow([i] + list(o))
            self._ok(buf.getvalue().encode('utf-8'), 'text/csv; charset=utf-8')
            return

        if path == '/cmd':
            qs = parse_qs(url.query)
            cmd = qs.get('c', [''])[0]
            if not cmd:
                self.send_error(400, 'missing c='); return
            ok = False
            console = getattr(self.server, 'console', None)
            if console:
                try:
                    console._handle(cmd); ok = True
                except Exception as e:
                    logger.exception("web /cmd 异常: %s", e)
            self._ok(json.dumps({'ok': ok, 'cmd': cmd}).encode('utf-8'),
                     'application/json')
            return

        self.send_error(404)


class WebDashboard:
    def __init__(self, robot, port=cfg.WEB_DASH_PORT):
        self.robot = robot
        self.port = port
        self.httpd = None
        self.thread = None

    def start(self):
        self.httpd = ThreadingHTTPServer(('0.0.0.0', self.port), _Handler)
        self.httpd.console = getattr(self.robot, 'console', None)
        self.thread = threading.Thread(target=self.httpd.serve_forever,
                                       name='WebDash', daemon=True)
        self.thread.start()
        logger.info("Web dashboard 启动 → http://<jetson_ip>:%d", self.port)

    def stop(self):
        try:
            if self.httpd: self.httpd.shutdown()
        except Exception: pass
