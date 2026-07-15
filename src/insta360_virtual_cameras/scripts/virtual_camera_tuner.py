#!/usr/bin/env python3

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters


PARAMS = [
    {
        "name": "fisheye_radius_scale",
        "label": "鱼眼有效半径",
        "type": "double",
        "min": 0.50,
        "max": 1.00,
        "step": 0.005,
        "default": 1.0,
    },
    {
        "name": "seam_z_offset",
        "label": "接缝 Z 分界",
        "type": "double",
        "min": -0.35,
        "max": 0.35,
        "step": 0.005,
        "default": 0.0,
    },
    {
        "name": "back_translation_z_offset",
        "label": "后镜头 Z 平移",
        "type": "double",
        "min": -0.20,
        "max": 0.20,
        "step": 0.002,
        "default": 0.0,
    },
    {
        "name": "cx_offset",
        "label": "全局中心 X",
        "type": "double",
        "min": -80.0,
        "max": 80.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "cy_offset",
        "label": "全局中心 Y",
        "type": "double",
        "min": -80.0,
        "max": 80.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "front_cx_offset",
        "label": "前镜头中心 X",
        "type": "double",
        "min": -120.0,
        "max": 120.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "front_cy_offset",
        "label": "前镜头中心 Y",
        "type": "double",
        "min": -120.0,
        "max": 120.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "back_cx_offset",
        "label": "后镜头中心 X",
        "type": "double",
        "min": -120.0,
        "max": 120.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "back_cy_offset",
        "label": "后镜头中心 Y",
        "type": "double",
        "min": -120.0,
        "max": 120.0,
        "step": 0.5,
        "default": 0.0,
    },
    {
        "name": "crop_size",
        "label": "裁剪尺寸",
        "type": "integer",
        "min": 0,
        "max": 2200,
        "step": 2,
        "default": 0,
    },
    {
        "name": "exposure_balance",
        "label": "曝光匹配",
        "type": "bool",
        "default": True,
    },
    {
        "name": "exposure_balance_alpha",
        "label": "曝光平滑",
        "type": "double",
        "min": 0.0,
        "max": 0.5,
        "step": 0.005,
        "default": 0.05,
    },
    {
        "name": "exposure_balance_max_gain",
        "label": "最大曝光增益",
        "type": "double",
        "min": 1.0,
        "max": 3.0,
        "step": 0.01,
        "default": 1.35,
    },
    {
        "name": "exposure_balance_radius_scale",
        "label": "曝光采样半径",
        "type": "double",
        "min": 0.20,
        "max": 0.95,
        "step": 0.01,
        "default": 0.70,
    },
]


INDEX_HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Insta360 虚拟相机调参</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #101214;
      --panel: #181c20;
      --line: #2b3238;
      --text: #eef2f4;
      --muted: #9ba8b3;
      --accent: #44c2a8;
      --warn: #f3b562;
      font-family: Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    }
    * { box-sizing: border-box; }
    body { margin: 0; background: var(--bg); color: var(--text); }
    header {
      height: 56px; display: flex; align-items: center; justify-content: space-between;
      padding: 0 20px; border-bottom: 1px solid var(--line); background: #12161a;
      position: sticky; top: 0; z-index: 2;
    }
    h1 { font-size: 18px; margin: 0; font-weight: 650; }
    main { max-width: 1120px; margin: 0 auto; padding: 20px; }
    .status { color: var(--muted); font-size: 13px; }
    .status.ok { color: var(--accent); }
    .status.bad { color: var(--warn); }
    .layout { display: grid; grid-template-columns: minmax(0, 1fr) 340px; gap: 16px; }
    .panel { background: var(--panel); border: 1px solid var(--line); border-radius: 8px; }
    .panel h2 { margin: 0; padding: 14px 16px; font-size: 14px; border-bottom: 1px solid var(--line); }
    .controls { padding: 8px 16px 16px; }
    .control { display: grid; grid-template-columns: 170px minmax(180px, 1fr) 92px; gap: 12px; align-items: center; min-height: 48px; border-bottom: 1px solid rgba(255,255,255,.06); }
    .control:last-child { border-bottom: 0; }
    label { color: var(--text); font-size: 14px; }
    input[type="range"] { width: 100%; accent-color: var(--accent); }
    input[type="number"] {
      width: 92px; height: 30px; border-radius: 6px; border: 1px solid var(--line);
      background: #0d1013; color: var(--text); padding: 0 8px;
    }
    input[type="checkbox"] { width: 20px; height: 20px; accent-color: var(--accent); }
    .actions { display: flex; gap: 8px; flex-wrap: wrap; padding: 12px 16px; border-top: 1px solid var(--line); }
    button {
      height: 34px; padding: 0 12px; border: 1px solid var(--line); border-radius: 6px;
      background: #20262b; color: var(--text); cursor: pointer;
    }
    button.primary { background: #1b5f54; border-color: #277d70; }
    button:hover { filter: brightness(1.1); }
    .hint { color: var(--muted); font-size: 13px; line-height: 1.55; padding: 14px 16px; }
    pre { margin: 0; padding: 14px 16px; overflow: auto; color: #d5dde4; font-size: 12px; line-height: 1.45; }
    @media (max-width: 900px) {
      .layout { grid-template-columns: 1fr; }
      .control { grid-template-columns: 1fr; gap: 6px; padding: 10px 0; }
      input[type="number"] { width: 100%; }
    }
  </style>
</head>
<body>
  <header>
    <h1>Insta360 虚拟相机调参</h1>
    <div id="status" class="status">连接中</div>
  </header>
  <main>
    <div class="layout">
      <section class="panel">
        <h2>实时参数</h2>
        <div id="controls" class="controls"></div>
        <div class="actions">
          <button class="primary" id="apply">应用当前界面值</button>
          <button id="refresh">刷新当前值</button>
          <button id="reset">恢复界面默认值</button>
        </div>
      </section>
      <aside class="panel">
        <h2>调参顺序</h2>
        <div class="hint">
          先调鱼眼有效半径去掉外圈光晕，再调接缝 Z 分界移动前后相机边界。
          如果接缝两侧几何错位，再调后镜头 Z 平移。曝光不一致时保持曝光匹配开启，
          画面闪烁则降低曝光平滑。
        </div>
        <h2>当前参数</h2>
        <pre id="json">{}</pre>
      </aside>
    </div>
  </main>
  <script>
    const defs = __PARAMS__;
    const values = {};
    const controls = document.getElementById('controls');
    const statusEl = document.getElementById('status');
    const jsonEl = document.getElementById('json');
    const pending = {};

    function setStatus(text, cls) {
      statusEl.textContent = text;
      statusEl.className = `status ${cls || ''}`;
    }

    function parseValue(def, raw) {
      if (def.type === 'bool') return Boolean(raw);
      if (def.type === 'integer') return parseInt(raw, 10);
      return parseFloat(raw);
    }

    function updateLocal(def, raw) {
      const value = parseValue(def, raw);
      if (def.type !== 'bool' && !Number.isFinite(value)) return;
      values[def.name] = value;
      pending[def.name] = value;
      jsonEl.textContent = JSON.stringify(values, null, 2);
      setStatus('有未应用参数', 'bad');
    }

    function render() {
      controls.innerHTML = '';
      for (const def of defs) {
        const row = document.createElement('div');
        row.className = 'control';
        const label = document.createElement('label');
        label.textContent = def.label;
        label.title = def.name;
        row.appendChild(label);

        if (def.type === 'bool') {
          const wrap = document.createElement('div');
          const checkbox = document.createElement('input');
          checkbox.type = 'checkbox';
          checkbox.checked = Boolean(values[def.name] ?? def.default);
          checkbox.addEventListener('change', () => {
            updateLocal(def, checkbox.checked);
            applyParams({[def.name]: checkbox.checked});
          });
          wrap.appendChild(checkbox);
          row.appendChild(wrap);
          row.appendChild(document.createElement('div'));
        } else {
          const range = document.createElement('input');
          range.type = 'range';
          range.min = def.min;
          range.max = def.max;
          range.step = def.step;
          range.value = values[def.name] ?? def.default;

          const number = document.createElement('input');
          number.type = 'number';
          number.min = def.min;
          number.max = def.max;
          number.step = def.step;
          number.value = range.value;

          const update = (raw) => {
            const parsed = parseValue(def, raw);
            if (!Number.isFinite(parsed)) return;
            range.value = parsed;
            number.value = parsed;
            updateLocal(def, parsed);
          };
          range.addEventListener('input', () => {
            number.value = range.value;
            updateLocal(def, range.value);
          });
          range.addEventListener('change', () => applyParams({[def.name]: parseValue(def, range.value)}));
          number.addEventListener('change', () => update(number.value));
          number.addEventListener('keydown', (event) => {
            if (event.key === 'Enter') {
              update(number.value);
              applyParams({[def.name]: parseValue(def, number.value)});
            }
          });
          row.appendChild(range);
          row.appendChild(number);
        }
        controls.appendChild(row);
      }
      jsonEl.textContent = JSON.stringify(values, null, 2);
    }

    async function applyParams(params) {
      if (!params || Object.keys(params).length === 0) {
        setStatus('没有未应用参数', 'ok');
        return;
      }
      Object.assign(values, params);
      jsonEl.textContent = JSON.stringify(values, null, 2);
      try {
        setStatus('写入中', '');
        const res = await fetch('/api/params', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify(params)
        });
        const data = await res.json();
        if (!data.ok) throw new Error(data.error || 'set failed');
        for (const key of Object.keys(params)) delete pending[key];
        setStatus('已连接', 'ok');
      } catch (err) {
        setStatus(err.message, 'bad');
      }
    }

    async function refresh() {
      try {
        setStatus('读取中', '');
        const res = await fetch('/api/params');
        const data = await res.json();
        if (!data.ok) throw new Error(data.error || 'get failed');
        Object.assign(values, data.values);
        for (const key of Object.keys(pending)) delete pending[key];
        setStatus('已连接', 'ok');
        render();
      } catch (err) {
        setStatus(err.message, 'bad');
      }
    }

    document.getElementById('apply').addEventListener('click', () => applyParams({...pending}));
    document.getElementById('refresh').addEventListener('click', refresh);
    document.getElementById('reset').addEventListener('click', () => {
      const defaults = {};
      for (const def of defs) defaults[def.name] = def.default;
      Object.assign(values, defaults);
      Object.assign(pending, defaults);
      render();
      applyParams(defaults);
      setTimeout(refresh, 250);
    });
    refresh();
  </script>
</body>
</html>
"""


class RosParamBridge:
    def __init__(self, node_name):
        self.node = rclpy.create_node("virtual_camera_tuner")
        self.target = node_name
        self.get_client = self.node.create_client(GetParameters, f"{node_name}/get_parameters")
        self.set_client = self.node.create_client(SetParameters, f"{node_name}/set_parameters")

    def wait_for_target(self, timeout_sec=0.2):
        return self.get_client.wait_for_service(timeout_sec=timeout_sec) and self.set_client.wait_for_service(timeout_sec=timeout_sec)

    def get_values(self):
        if not self.wait_for_target():
            raise RuntimeError(f"ROS node {self.target} parameter service not available")
        request = GetParameters.Request()
        request.names = [param["name"] for param in PARAMS]
        response = self._call(self.get_client, request)
        values = {}
        for definition, value in zip(PARAMS, response.values):
            values[definition["name"]] = self._from_parameter_value(definition, value)
        return values

    def set_values(self, values):
        if not self.wait_for_target():
            raise RuntimeError(f"ROS node {self.target} parameter service not available")
        request = SetParameters.Request()
        for definition in PARAMS:
            name = definition["name"]
            if name not in values:
                continue
            request.parameters.append(self._to_parameter(definition, values[name]))
        if not request.parameters:
            return []
        response = self._call(self.set_client, request)
        failed = [result.reason for result in response.results if not result.successful]
        if failed:
            raise RuntimeError("; ".join(reason or "parameter rejected" for reason in failed))
        return response.results

    def _call(self, client, request, timeout_sec=3.0):
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        if not future.done():
            raise RuntimeError("ROS parameter service timeout")
        result = future.result()
        if result is None:
            raise RuntimeError("ROS parameter service failed")
        return result

    @staticmethod
    def _to_parameter(definition, raw):
        value = ParameterValue()
        if definition["type"] == "bool":
            value.type = ParameterType.PARAMETER_BOOL
            value.bool_value = bool(raw)
        elif definition["type"] == "integer":
            value.type = ParameterType.PARAMETER_INTEGER
            value.integer_value = int(raw)
        else:
            value.type = ParameterType.PARAMETER_DOUBLE
            value.double_value = float(raw)
        return Parameter(name=definition["name"], value=value)

    @staticmethod
    def _from_parameter_value(definition, value):
        if definition["type"] == "bool":
            return bool(value.bool_value)
        if definition["type"] == "integer":
            return int(value.integer_value)
        return float(value.double_value)


def make_handler(bridge):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def _json(self, payload, status=200):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/index.html"):
                html = INDEX_HTML.replace("__PARAMS__", json.dumps(PARAMS, ensure_ascii=False))
                body = html.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            if self.path.startswith("/api/params"):
                try:
                    self._json({"ok": True, "values": bridge.get_values()})
                except Exception as exc:
                    self._json({"ok": False, "error": str(exc)}, 503)
                return
            self.send_error(404)

        def do_POST(self):
            if not self.path.startswith("/api/params"):
                self.send_error(404)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                payload = json.loads(self.rfile.read(length).decode("utf-8") or "{}")
                bridge.set_values(payload)
                self._json({"ok": True})
            except Exception as exc:
                self._json({"ok": False, "error": str(exc)}, 400)

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--target-node", default="/virtual_cameras")
    args, _ = parser.parse_known_args()

    rclpy.init()
    bridge = RosParamBridge(args.target_node)

    def spin_node():
        try:
            rclpy.spin(bridge.node)
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=spin_node, daemon=True)
    spin_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(bridge))
    print(f"Virtual camera tuner: http://{args.host}:{args.port}", flush=True)
    print(f"Target ROS node: {args.target_node}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        bridge.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
