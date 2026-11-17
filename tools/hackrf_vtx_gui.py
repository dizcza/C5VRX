#!/usr/bin/env python3
"""Local web GUI for the HackRF bench VTX (tools/hackrf_vtx.sh, hacktv).

    python3 tools/hackrf_vtx_gui.py            # then open http://127.0.0.1:8090
    python3 tools/hackrf_vtx_gui.py --port 8091 --host 0.0.0.0

Pick any channel (5 GHz tables, Lowrace, 2.4 GHz band G) or type any MHz,
NTSC/PAL, deviation, TX gain, the amplifier and the input (test pattern or a
video file), then TRANSMIT; every change restarts hacktv (~1 s). STOP ends
the transmission. Standard library only; one hacktv at a time.
"""

import argparse
import json
import os
import signal
import subprocess
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(HERE, "hackrf_vtx.sh")

lock = threading.Lock()
state = {"proc": None, "params": None, "started": 0.0, "exit": None, "banner": None}
log = deque(maxlen=60)


def _reader(proc):
    for line in proc.stdout:
        log.append(time.strftime("%H:%M:%S ") + line.rstrip())
    rc = proc.wait()
    with lock:
        if state["proc"] is proc:
            state["exit"] = rc
            state["proc"] = None
    log.append(time.strftime("%H:%M:%S ") + f"hacktv exited ({rc})")


def stop():
    with lock:
        proc, state["proc"] = state["proc"], None
    if proc and proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)   # hacktv stops the HackRF cleanly on SIGINT
            proc.wait(timeout=3)
        except Exception:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        log.append(time.strftime("%H:%M:%S ") + "stopped")


def start(p):
    target = str(p.get("target", "")).strip().upper()
    if not target:
        raise ValueError("no channel or frequency")
    if target.isdigit() and not 1 <= int(target) <= 7250:
        raise ValueError("frequency out of range")
    dev = float(p.get("dev", 1.0))
    gain = int(p.get("gain", 0))
    if not 0.1 <= dev <= 2.0 or not 0 <= gain <= 47:
        raise ValueError("deviation 0.1..2.0, gain 0..47")
    cmd = [SCRIPT, target, "--pal" if p.get("pal") else "--ntsc", "--dev", str(dev), "--gain", str(gain)]
    if p.get("amp"):
        cmd.append("--amp")
    inp = str(p.get("input", "")).strip()
    if inp and inp != "test":
        if not os.path.exists(os.path.expanduser(inp)):
            raise ValueError("input file not found")
        cmd += ["--input", os.path.expanduser(inp)]
    stop()
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            start_new_session=True)
    with lock:
        state.update(proc=proc, params=dict(p, target=target), started=time.time(), exit=None)
    threading.Thread(target=_reader, args=(proc,), daemon=True).start()


def status():
    with lock:
        proc = state["proc"]
        return {
            "running": bool(proc and proc.poll() is None),
            "params": state["params"],
            "since_s": time.time() - state["started"] if proc else None,
            "exit": state["exit"],
            "log": list(log)[-25:],
            "banner": state["banner"],
        }


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>HackRF VTX</title>
<style>
:root { --bg:#111418; --card:#1b2027; --ink:#e6e9ee; --dim:#8a94a3; --acc:#4cc2ff; --ok:#3ccf7a; --warn:#ffb443; --bad:#ff5a5a; }
* { box-sizing:border-box; }
body { margin:0; background:var(--bg); color:var(--ink); font:15px/1.4 system-ui, sans-serif; }
main { max-width:920px; margin:0 auto; padding:16px; }
h1 { font-size:18px; margin:0 0 12px; display:flex; gap:10px; align-items:center; }
.dot { width:12px; height:12px; border-radius:50%; background:var(--dim); }
.dot.on { background:var(--bad); box-shadow:0 0 8px var(--bad); }
.card { background:var(--card); border-radius:10px; padding:14px; margin-bottom:14px; }
.big { font-size:34px; font-weight:700; }
.row { display:flex; flex-wrap:wrap; gap:10px 18px; align-items:center; }
.kv { color:var(--dim); }
button { background:#26303b; color:var(--ink); border:1px solid #3a4756; border-radius:8px; padding:11px 15px; font-size:15px; cursor:pointer; }
button:hover { border-color:var(--acc); }
button.sel { background:var(--acc); color:#000; border-color:var(--acc); }
button.tx { background:#1f6f45; border-color:var(--ok); font-weight:700; }
button.stop { background:#7a2323; border-color:var(--bad); font-weight:700; }
.grid { display:grid; grid-template-columns:76px repeat(8, 1fr); gap:4px; }
.grid button { padding:7px 2px; font-size:12.5px; }
.grid .lab { color:var(--dim); font-size:13px; align-self:center; }
input[type=text], input[type=number] { background:#0e1115; color:var(--ink); border:1px solid #3a4756; border-radius:8px; padding:10px; font-size:15px; }
input[type=range] { width:180px; }
table.res { border-collapse:collapse; font-size:13.5px; width:100%; }
table.res th, table.res td { border:1px solid #3a4756; padding:5px 7px; text-align:center; }
table.res td:first-child { text-align:left; color:var(--dim); }
#log { font:12.5px/1.5 ui-monospace, monospace; color:var(--dim); white-space:pre; max-height:260px; overflow:auto; }
.warn { color:var(--warn); }
</style></head><body><main>
<div id="banner" style="display:none;font-size:42px;font-weight:800;text-align:center;padding:26px;border-radius:12px;margin-bottom:14px;color:#000"></div>
<h1><span id="dot" class="dot"></span> HackRF bench VTX <span id="state" class="kv"></span></h1>

<div class="card">
  <div class="row"><span class="big" id="now">—</span></div>
  <div class="row" style="margin-top:10px">
    <button class="tx" id="tx">TRANSMIT</button><button class="stop" id="stop">STOP</button>
    <span class="kv">selected: <b id="sel">R1</b></span>
    <input type="number" id="mhz" min="1" max="7250" placeholder="any MHz" style="width:120px">
    <button id="usemhz">USE MHz</button>
  </div>
</div>

<div class="card">
  <div class="row">
    <label><input type="radio" name="std" value="ntsc" checked> NTSC</label>
    <label><input type="radio" name="std" value="pal"> PAL</label>
    <span class="kv">deviation <b id="devv">1.00</b></span><input type="range" id="dev" min="0.3" max="1.6" step="0.05" value="1.0">
    <span class="kv">TX gain <b id="gainv">20</b> dB</span><input type="range" id="gain" min="0" max="47" step="1" value="20">
    <label class="warn"><input type="checkbox" id="amp"> amp (+11 dB; gave no signal at 5.8 GHz)</label>
  </div>
  <div class="row" style="margin-top:10px">
    <span class="kv">input</span><input type="text" id="input" value="test" style="width:420px" placeholder="test, or a video file path">
    <label><input type="checkbox" id="auto" checked> apply changes live</label>
  </div>
  <div class="kv" style="margin-top:8px">Deviation 1.0 = 6.7 MHz sync tip to white. Every change restarts hacktv (~1 s).
  Keep the power low and within your local limits; a bench link needs little.</div>
</div>

<div class="card"><div class="grid" id="grid"></div></div>
<div class="card">
  <div class="kv" style="margin-bottom:8px">C5VRX bench results with this source (2026-11-17, docs/FINDINGS.md): sync pulses found / expected,
  C5 on the bench, NTSC test pattern, deviation 1.0, LEVEL gain, HackRF TX gain 20 (5658: 47). C/N from the C5's RX_LEVEL (scale calibrated at 5 GHz).
  2370/2390: mean of the repeat test (8 visits each, 4 s windows at 2 s and 14 s after tuning; 2370 without the one window where the antenna
  was touched: 78.6 %, C/N 8.3). Other columns: one 5 s window.</div>
  <table class="res">
    <tr><th>MHz</th><th>2370</th><th>2390</th><th>2410</th><th>2430</th><th>2450</th><th>2470</th><th>2490</th><th>2510</th><th>5658</th></tr>
    <tr><td>sync %</td><td>98.3</td><td>96.9</td><td>64</td><td>43</td><td>98</td><td>98</td><td>98</td><td>99</td><td>98</td></tr>
    <tr><td>C/N dB</td><td>14.1</td><td>15.3</td><td>22.2</td><td>20.4</td><td>26.3</td><td>19.4</td><td>23.1</td><td>27.5</td><td>20.7</td></tr>
    <tr><td>sync %, TX gain 35</td><td>97.5</td><td>99.6</td><td></td><td></td><td></td><td></td><td></td><td></td><td></td></tr>
  </table>
  <div class="kv" style="margin-top:8px">2370/2390: tuned correctly (porch offset as on every other channel); 8-13 dB less C/N than at 2450-2510
  from the same setting, still 96-98 % syncs; a hand on the antenna (8.3 dB) took 2370 to 79 %. At TX gain 35 they decode 97-100 %.
  2410/2430: strong signal but Wi-Fi traffic (channels 1-6) costs syncs. 5658: the HackRF is ~20 dB weaker at 5.8 GHz.</div>
</div>

<div class="card"><div id="log"></div></div>
</main>
<script>
const BANDS = [
  ["R", "Raceband", [5658,5695,5732,5769,5806,5843,5880,5917]],
  ["A", "Boscam A", [5865,5845,5825,5805,5785,5765,5745,5725]],
  ["B", "Boscam B", [5733,5752,5771,5790,5809,5828,5847,5866]],
  ["E", "Boscam E", [5705,5685,5665,5645,5885,5905,5925,5945]],
  ["F", "Fatshark", [5740,5760,5780,5800,5820,5840,5860,5880]],
  ["L", "C5VRX L", [5362,5399,5436,5473,5510,5547,5584,5621]],
  ["LR", "Lowrace", [5333,5373,5413,5453,5493,5533,5573,5613]],
  ["G", "2.4 GHz", [2370,2390,2410,2430,2450,2470,2490,2510]],
];
const $ = id => document.getElementById(id);
let target = "R1";
for (const [b, name, f] of BANDS) {
  const l = document.createElement("span"); l.className = "lab"; l.textContent = name; $("grid").appendChild(l);
  f.forEach((mhz, i) => {
    const btn = document.createElement("button"); btn.textContent = b + (i + 1) + " " + mhz;
    btn.dataset.t = b + (i + 1); btn.onclick = () => pick(b + (i + 1)); $("grid").appendChild(btn);
  });
}
function params() {
  return { target, pal: document.querySelector("input[name=std]:checked").value === "pal",
           dev: parseFloat($("dev").value), gain: parseInt($("gain").value), amp: $("amp").checked,
           input: $("input").value };
}
async function post(path, body) {
  const r = await fetch(path, {method: "POST", headers: {"Content-Type": "application/json"}, body: JSON.stringify(body || {})});
  const j = await r.json(); if (!r.ok) alert(j.error || "error"); refresh();
}
let running = false;
function pick(t) { target = t; $("sel").textContent = t; mark(); if (running && $("auto").checked) post("api/start", params()); }
function mark() { document.querySelectorAll(".grid button").forEach(b => b.classList.toggle("sel", b.dataset.t === target)); }
$("usemhz").onclick = () => { const m = parseInt($("mhz").value); if (m > 0) pick(String(m)); };
$("tx").onclick = () => post("api/start", params());
$("stop").onclick = () => post("api/stop");
$("dev").oninput = () => $("devv").textContent = parseFloat($("dev").value).toFixed(2);
$("gain").oninput = () => $("gainv").textContent = $("gain").value;
for (const id of ["dev", "gain", "amp"]) $(id).onchange = () => { if (running && $("auto").checked) post("api/start", params()); };
document.querySelectorAll("input[name=std]").forEach(r => r.onchange = () => { if (running && $("auto").checked) post("api/start", params()); });
async function refresh() {
  const d = await (await fetch("api/status")).json();
  running = d.running;
  $("dot").className = "dot" + (d.running ? " on" : "");
  $("state").textContent = d.running ? "ON AIR " + Math.round(d.since_s) + " s" : "off" + (d.exit != null ? " (exit " + d.exit + ")" : "");
  const p = d.params;
  $("now").textContent = d.running && p ? p.target + "  " + (p.pal ? "PAL" : "NTSC") + "  dev " + p.dev + "  gain " + p.gain + (p.amp ? " +amp" : "") + "  " + (p.input || "test") : "not transmitting";
  $("log").textContent = d.log.slice().reverse().join("\n");
  const bn = $("banner");
  if (d.banner) { bn.style.display = "block"; bn.style.background = d.banner.color || "#ffb443"; bn.innerHTML = d.banner.text; }
  else bn.style.display = "none";
}
mark(); refresh(); setInterval(refresh, 500);
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/":
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/status":
            self._json(status())
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            p = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._json({"error": "bad json"}, 400)
        if self.path == "/api/start":
            try:
                start(p)
            except (ValueError, OSError) as e:
                return self._json({"error": str(e)}, 400)
            return self._json({"ok": True})
        if self.path == "/api/banner":   # test scripts: a large prompt on the page (text, color), {} clears
            with lock:
                state["banner"] = p if p.get("text") else None
            return self._json({"ok": True})
        if self.path == "/api/stop":
            stop()
            return self._json({"ok": True})
        self._json({"error": "not found"}, 404)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8090)
    a = ap.parse_args()
    srv = ThreadingHTTPServer((a.host, a.port), Handler)
    print(f"HackRF VTX GUI on http://{a.host}:{a.port}/ (Ctrl-C stops it and the transmission)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop()


if __name__ == "__main__":
    main()
