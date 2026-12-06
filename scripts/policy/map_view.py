"""Watch mapd's map build, live, in a browser on the Mac.

    python3 scripts/policy/map_view.py                    the robot (root@microduck.local)
    python3 scripts/policy/map_view.py --host root@IP     another address
    python3 scripts/policy/map_view.py --socket PATH      a mapd socket on this machine

Then open http://127.0.0.1:8770 (printed at start; --open opens it). It only reads: `map.stream`
for the pose (mapd sends it four times a second) and `map.grid` at the map's own 2.5 cm cells once
a second. Nothing is installed on the robot: ssh forwards mapd's socket, /run/mapd/map.sock, to a
temporary one here. Python's standard library only.

In the page: drag to pan, wheel to zoom, F fits the map, Space follows the robot, S shows or hides
the stops, T clears the trail. The map changes when a stop is finished (mapd inks one stop at a
time); the robot and its trail move all the time.
"""
import argparse, atexit, hashlib, http.server, json, os, signal, socket, subprocess, sys, tempfile, threading, time, webbrowser

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # so a plain kill also closes the ssh forward

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--host", default="root@microduck.local", help="ssh target whose mapd socket is forwarded")
ap.add_argument("--socket", help="a mapd socket on this machine, instead of ssh")
ap.add_argument("--remote-socket", default="/run/mapd/map.sock")
ap.add_argument("--port", type=int, default=8770)
ap.add_argument("--res", type=float, default=0.025, help="cell size asked of map.grid, metres")
ap.add_argument("--period", type=float, default=1.0, help="seconds between map.grid calls")
ap.add_argument("--open", action="store_true", help="open the page in the default browser")
args = ap.parse_args()

lock = threading.Lock()
live = {"state": None, "state_at": 0.0, "status": None, "grid": None, "version": 0, "grid_at": 0.0,
        "error": "connecting"}

sock_path = args.socket
if not sock_path:
    tmp = tempfile.mkdtemp(prefix="mapview-")
    sock_path = os.path.join(tmp, "map.sock")
    ssh = subprocess.Popen(["ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes",
                            "-o", "ServerAliveInterval=5", "-o", "StreamLocalBindUnlink=yes",
                            "-L", f"{sock_path}:{args.remote_socket}", args.host])

    def close_ssh():
        ssh.terminate()
        try:
            os.unlink(sock_path); os.rmdir(tmp)
        except OSError:
            pass
    atexit.register(close_ssh)
    for _ in range(100):
        if os.path.exists(sock_path) or ssh.poll() is not None: break
        time.sleep(0.1)
    if ssh.poll() is not None:
        sys.exit(f"ssh to {args.host} ended (is the robot on?)")


def connect():
    s = socket.socket(socket.AF_UNIX)
    s.settimeout(10)
    s.connect(sock_path)
    return s, s.makefile("r")


def call(s, f, method, params=None):
    s.sendall((json.dumps({"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}) + "\n").encode())
    m = json.loads(f.readline())
    if m.get("error"): raise RuntimeError(f"{method}: {m['error'].get('message')}")
    return m["result"]


def note(err):
    with lock: live["error"] = err


def poses():
    """map.stream: the status once, then a map.state four times a second."""
    while True:
        try:
            s, f = connect()
            first = call(s, f, "map.stream")
            with lock: live["status"] = first; live["state"] = first.get("state"); live["state_at"] = time.time()
            for line in f:
                m = json.loads(line)
                if m.get("method") == "map.state":
                    with lock: live["state"] = m["params"]; live["state_at"] = time.time(); live["error"] = None
            note("mapd closed the stream")
        except (OSError, ValueError, RuntimeError) as e:
            note(f"no mapd: {e}")
        time.sleep(2)


def grids():
    """map.grid and map.status, on one connection; the version moves only when the grid does."""
    last = None
    while True:
        try:
            s, f = connect()
            while True:
                g = call(s, f, "map.grid", {"res_m": args.res})
                st = call(s, f, "map.status")
                h = hashlib.md5((g.get("cells", "") + json.dumps(g.get("keyframes", []))).encode()).hexdigest()
                with lock:
                    live["status"] = st; live["grid_at"] = time.time()
                    if h != last:
                        g.pop("pose", None)
                        live["grid"] = g; live["version"] += 1; last = h
                time.sleep(args.period)
        except (OSError, ValueError, RuntimeError, KeyError) as e:
            note(f"no mapd: {e}")
        time.sleep(2)


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Dukki map</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  :root { --bg:#1b1d21; --panel:rgba(27,29,33,.86); --ink:#e8e8e8; --dim:#a0a4ab; --unknown:#5a5e66; }
  html,body { margin:0; height:100%; background:var(--bg); color:var(--ink);
    font:13px/1.45 -apple-system, "Segoe UI", system-ui, sans-serif; overflow:hidden; }
  canvas { display:block; width:100vw; height:100vh; cursor:grab; }
  canvas.drag { cursor:grabbing; }
  #bar { position:fixed; left:12px; top:12px; background:var(--panel); padding:8px 12px; border-radius:8px;
    max-width:calc(100vw - 48px); font-variant-numeric:tabular-nums; }
  #bar b { font-weight:600; }
  #bar .dim { color:var(--dim); }
  #lost { color:#ffb347; } #err { color:#ff7b72; }
  #keys { position:fixed; right:12px; top:12px; background:var(--panel); padding:6px; border-radius:8px; display:flex; gap:6px; }
  button { font:inherit; color:var(--ink); background:#33373e; border:0; border-radius:6px; padding:5px 10px; cursor:pointer; }
  button.on { background:#2f6f4f; }
  button:hover { background:#454a53; } button.on:hover { background:#38825c; }
</style></head><body>
<canvas id="c"></canvas>
<div id="bar"><b id="stops">no map yet</b> <span id="mode"></span> <span id="lost"></span>
  <div class="dim" id="more"></div><div id="err"></div></div>
<div id="keys"><button id="fit" title="F">Fit</button><button id="follow" title="Space">Follow</button>
  <button id="stopsb" class="on" title="S">Stops</button><button id="clear" title="T">Clear trail</button></div>
<script>
const cv = document.getElementById('c'), ctx = cv.getContext('2d'), $ = id => document.getElementById(id);
let grid = null, img = null, state = null, status = null, age = 0, error = null, version = 0, fitted = false;
let trail = [], view = {cx: 0, cy: 0, ppm: 90}, follow = false, showStops = true;
const sx = x => cv.clientWidth / 2 + (x - view.cx) * view.ppm, sy = y => cv.clientHeight / 2 - (y - view.cy) * view.ppm;

function size() { const d = devicePixelRatio || 1; cv.width = cv.clientWidth * d; cv.height = cv.clientHeight * d; draw(); }
addEventListener('resize', size);

function setGrid(g) {
  grid = g; img = null;
  if (!g || !g.width || !g.height) return;
  const off = document.createElement('canvas'); off.width = g.width; off.height = g.height;
  const o = off.getContext('2d'), im = o.createImageData(g.width, g.height), c = g.cells;
  for (let r = 0; r < g.height; r++) for (let k = 0; k < g.width; k++) {
    const ch = c.charCodeAt(r * g.width + k), p = ((g.height - 1 - r) * g.width + k) * 4;   // row 0 is the lowest y
    const v = ch === 35 ? [20, 22, 26] : ch === 46 ? [244, 244, 240] : [90, 94, 102];       // '#', '.', '?'
    im.data[p] = v[0]; im.data[p + 1] = v[1]; im.data[p + 2] = v[2]; im.data[p + 3] = 255;
  }
  o.putImageData(im, 0, 0); img = off;
  if (!fitted) { fit(); fitted = true; }
}

function fit() {
  if (!grid || !grid.width) return;
  const w = grid.width * grid.res_m, h = grid.height * grid.res_m;
  view.cx = grid.origin[0] + w / 2; view.cy = grid.origin[1] + h / 2;
  view.ppm = Math.max(10, Math.min((cv.clientWidth - 60) / w, (cv.clientHeight - 110) / h));
  draw();
}

function draw() {
  const d = devicePixelRatio || 1, W = cv.clientWidth, H = cv.clientHeight;
  ctx.setTransform(d, 0, 0, d, 0, 0);
  ctx.fillStyle = '#5a5e66'; ctx.fillRect(0, 0, W, H);
  const pose = state && state.pose;
  if (follow && pose) { view.cx = pose.x; view.cy = pose.y; }
  if (img) {
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(img, sx(grid.origin[0]), sy(grid.origin[1] + grid.height * grid.res_m),
                  grid.width * grid.res_m * view.ppm, grid.height * grid.res_m * view.ppm);
  }
  // a line every metre, faint, once they are far enough apart to read
  if (view.ppm > 25) {
    ctx.strokeStyle = 'rgba(120,130,150,.28)'; ctx.lineWidth = 1; ctx.beginPath();
    const x0 = view.cx - W / 2 / view.ppm, x1 = view.cx + W / 2 / view.ppm, y0 = view.cy - H / 2 / view.ppm, y1 = view.cy + H / 2 / view.ppm;
    for (let x = Math.ceil(x0); x <= x1; x++) { ctx.moveTo(Math.round(sx(x)) + .5, 0); ctx.lineTo(Math.round(sx(x)) + .5, H); }
    for (let y = Math.ceil(y0); y <= y1; y++) { ctx.moveTo(0, Math.round(sy(y)) + .5); ctx.lineTo(W, Math.round(sy(y)) + .5); }
    ctx.stroke();
  }
  if (trail.length > 1) {
    ctx.strokeStyle = 'rgba(46,134,222,.75)'; ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.beginPath();
    let pen = false;
    for (const p of trail) { if (!p) { pen = false; continue; } if (pen) ctx.lineTo(sx(p[0]), sy(p[1])); else ctx.moveTo(sx(p[0]), sy(p[1])); pen = true; }
    ctx.stroke();
  }
  if (showStops && grid && grid.keyframes) {
    const r = Math.max(3, Math.min(6, view.ppm * 0.035));
    ctx.font = '11px -apple-system, system-ui, sans-serif'; ctx.textBaseline = 'middle';
    grid.keyframes.forEach((k, i) => {
      const x = sx(k.x), y = sy(k.y);
      ctx.strokeStyle = '#d63031'; ctx.lineWidth = 1.5; ctx.beginPath();
      ctx.moveTo(x, y); ctx.lineTo(x + Math.cos(k.yaw) * r * 2.6, y - Math.sin(k.yaw) * r * 2.6); ctx.stroke();
      ctx.fillStyle = '#d63031'; ctx.beginPath(); ctx.arc(x, y, r, 0, 7); ctx.fill();
      if (view.ppm > 110) { ctx.fillStyle = '#7a1213'; ctx.fillText(String(i), x + r + 3, y - r - 2); }
    });
  }
  if (pose) {
    const x = sx(pose.x), y = sy(pose.y), L = Math.max(11, view.ppm * 0.11), lost = !!state.lost;
    if (state.collecting) {
      ctx.strokeStyle = 'rgba(39,174,96,.9)'; ctx.lineWidth = 2; ctx.beginPath();
      ctx.arc(x, y, L * (1.5 + 0.25 * Math.sin(performance.now() / 180)), 0, 7); ctx.stroke();
    }
    ctx.save(); ctx.translate(x, y); ctx.rotate(-pose.yaw);
    ctx.fillStyle = lost ? '#f39c12' : '#27ae60'; ctx.strokeStyle = '#10261a'; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(L, 0); ctx.lineTo(-L * 0.7, L * 0.62); ctx.lineTo(-L * 0.35, 0); ctx.lineTo(-L * 0.7, -L * 0.62); ctx.closePath();
    ctx.fill(); ctx.stroke(); ctx.restore();
  }
  // one metre, bottom left
  const bx = 16, by = H - 22;
  ctx.strokeStyle = '#e8e8e8'; ctx.fillStyle = '#e8e8e8'; ctx.lineWidth = 2; ctx.beginPath();
  ctx.moveTo(bx, by - 5); ctx.lineTo(bx, by); ctx.lineTo(bx + view.ppm, by); ctx.lineTo(bx + view.ppm, by - 5); ctx.stroke();
  ctx.font = '12px -apple-system, system-ui, sans-serif'; ctx.textBaseline = 'bottom'; ctx.fillText('1 m', bx + 4, by - 4);
}

function text() {
  const n = state ? state.keyframes : 0;
  $('stops').textContent = n ? n + (n === 1 ? ' stop' : ' stops') : 'no map yet';
  $('mode').textContent = !state ? '' : state.lost ? '' : state.collecting ? '· tracking · looking around' : state.pose ? '· tracking' : '';
  $('lost').textContent = state && state.lost ? '· lost: ' + state.lost : '';
  const bits = [];
  if (grid && grid.width) bits.push((grid.width * grid.res_m).toFixed(1) + ' × ' + (grid.height * grid.res_m).toFixed(1) + ' m');
  if (state && state.pose) bits.push('x ' + state.pose.x.toFixed(2) + '  y ' + state.pose.y.toFixed(2) + '  yaw ' + (state.pose.yaw * 180 / Math.PI).toFixed(0) + '°');
  if (status) { bits.push(status.loops + ' loops'); bits.push(status.relocalizations + ' relocalised');
    if (status.island_keyframes) bits.push(status.island_keyframes + ' stops on an island'); }
  $('more').textContent = bits.join('  ·  ');
  const un = status && status.unavailable;
  $('err').textContent = error ? error : un ? 'mapd: ' + un : age > 3 ? 'no pose for ' + age.toFixed(0) + ' s' : '';
}

async function pollState() {
  try {
    const r = await fetch('/state'); const j = await r.json();
    state = j.state; status = j.status; age = j.age_s; error = j.error;
    const p = state && state.pose;
    if (p) {
      const last = trail.length ? trail[trail.length - 1] : null;
      if (!last) trail.push([p.x, p.y]);
      else { const dd = Math.hypot(p.x - last[0], p.y - last[1]);
        if (dd > 0.5) trail.push(null, [p.x, p.y]);          // a jump: the map moved under it, start a new stroke
        else if (dd > 0.01) trail.push([p.x, p.y]); }
      if (trail.length > 20000) trail.splice(0, 5000);
    }
    if (j.version !== version) {
      const g = await (await fetch('/grid')).json(); version = g.version; setGrid(g.grid);
    }
  } catch (e) { error = 'the viewer script is not answering'; }
  text(); draw(); setTimeout(pollState, 200);
}

let drag = null;
cv.addEventListener('pointerdown', e => { drag = [e.clientX, e.clientY]; cv.classList.add('drag'); cv.setPointerCapture(e.pointerId); setFollow(false); });
cv.addEventListener('pointermove', e => { if (!drag) return; view.cx -= (e.clientX - drag[0]) / view.ppm; view.cy += (e.clientY - drag[1]) / view.ppm; drag = [e.clientX, e.clientY]; draw(); });
cv.addEventListener('pointerup', () => { drag = null; cv.classList.remove('drag'); });
cv.addEventListener('wheel', e => {
  e.preventDefault();
  const k = Math.exp(-e.deltaY * 0.0015), wx = view.cx + (e.clientX - cv.clientWidth / 2) / view.ppm, wy = view.cy - (e.clientY - cv.clientHeight / 2) / view.ppm;
  view.ppm = Math.max(8, Math.min(1200, view.ppm * k));
  view.cx = wx - (e.clientX - cv.clientWidth / 2) / view.ppm; view.cy = wy + (e.clientY - cv.clientHeight / 2) / view.ppm; draw();
}, {passive: false});
function setFollow(v) { follow = v; $('follow').classList.toggle('on', v); draw(); }
function setStops(v) { showStops = v; $('stopsb').classList.toggle('on', v); draw(); }
$('fit').onclick = () => { setFollow(false); fit(); };
$('follow').onclick = () => setFollow(!follow);
$('stopsb').onclick = () => setStops(!showStops);
$('clear').onclick = () => { trail = []; draw(); };
addEventListener('keydown', e => {
  if (e.key === 'f') { setFollow(false); fit(); } else if (e.key === ' ') { e.preventDefault(); setFollow(!follow); }
  else if (e.key === 's') setStops(!showStops); else if (e.key === 't') { trail = []; draw(); }
});
size(); pollState();
</script></body></html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, body, kind):
        body = body.encode()
        self.send_response(200)
        self.send_header("Content-Type", kind); self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers(); self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/":
            self.send(PAGE, "text/html; charset=utf-8")
        elif path == "/state":
            with lock:
                body = json.dumps({"state": live["state"], "status": live["status"], "error": live["error"],
                                   "age_s": round(time.time() - live["state_at"], 1) if live["state_at"] else 0,
                                   "version": live["version"]})
            self.send(body, "application/json")
        elif path == "/grid":
            with lock:
                body = json.dumps({"grid": live["grid"], "version": live["version"]})
            self.send(body, "application/json")
        else:
            self.send_error(404)


for target in (poses, grids):
    threading.Thread(target=target, daemon=True).start()
server = http.server.ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
url = f"http://127.0.0.1:{args.port}"
print(f"map viewer on {url}  (Ctrl-C to stop)", flush=True)
if args.open: webbrowser.open(url)
try:
    server.serve_forever()
except KeyboardInterrupt:
    pass
