"""Watch the robot from a browser on the Mac: its map, its autonomy and its camera on one page.

mapd's map as it builds, what autod is about, and the camera with what the detectors see in it.

    python3 scripts/policy/map_view.py                    the robot (root@microduck.local)
    python3 scripts/policy/map_view.py --host root@IP     another address
    python3 scripts/policy/map_view.py --socket PATH      a mapd socket on this machine
    python3 scripts/policy/map_view.py --no-camera        the map alone

Then open http://127.0.0.1:8770 (printed at start; --open opens it). It only reads: `map.stream`
for the pose (mapd sends it four times a second) and `map.grid` at the map's own 2.5 cm cells once
a second. Nothing is installed on the robot: ssh forwards mapd's socket, /run/mapd/map.sock, to a
temporary one here. Python's standard library only.

In the page: drag to pan, wheel to zoom, F fits the map, Space follows the robot, S shows or hides
the stops, T clears the trail. The map changes when a stop is finished (mapd inks one stop at a
time); the robot and its trail move all the time.

With the duck on its own (`robotctl autonomous on`) the page also shows what autod is about, read
from its status socket (/run/autod/status.sock, there when autod runs with --status-socket, as
push-daemons.sh starts it): the route it is walking (orange, dashed; grey for a straight-line goal)
and its goal, where it was stopped and is keeping off (crosses, fading over the minute the planner
heeds them; a violet ring where the floor ended, which is kept), goals it gave up on (small
squares), what the obstacle gate has in front of it this second (pink dots) and, in the bar, what
it is doing, the speed it asks for and how far ahead the way is clear. A shows or hides all of it.

A duck that remembers where things are (autod --remember, as push-daemons.sh starts it) has them on
the map too: a diamond with its name at each thing the camera has named twice or more, teal for a
thing that stays where it is and violet, fading over the five minutes it is kept, for one that
moves about (a person, a cat, a dog, a bird, a ball); zoomed in, each also says how many looks it
was found in. O shows or hides them. They are autod's, so they are there only while the duck is on
its own. A duck that greets (autod --greet) has a dashed violet ring, half a metre across the
radius, round whoever it is walking up to or greeting, and the bar says who.

The camera is beside the map: mediad's video (WebRTC, the stream its own console shows) with the
detectors' boxes drawn over it, each with its name and score, and under it a list of what was seen
in the last two minutes. The boxes are there when a detector's overlay is on ([things_detector]
enabled in robotd.toml; dukki docs/vision-setup.md). ssh forwards mediad's signalling port, which
the board serves on loopback only, to --camera-port here; the video itself comes straight from the
robot over the network. C shows or hides the camera, and hidden it is disconnected, so the robot
stops encoding for it. The page only watches: it sends the robot nothing but the request for video.
With --socket there is no ssh and no camera unless --camera names a signalling server
(scripts/policy/camera_feed.py is a stand-in for one, for working on this page with no robot).
"""
import argparse, atexit, hashlib, http.server, json, os, signal, socket, subprocess, sys, tempfile, threading, time, webbrowser

signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))   # so a plain kill also closes the ssh forward

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--host", default="root@microduck.local", help="ssh target whose mapd socket is forwarded")
ap.add_argument("--socket", help="a mapd socket on this machine, instead of ssh")
ap.add_argument("--remote-socket", default="/run/mapd/map.sock")
ap.add_argument("--auto-socket", help="an autod status socket on this machine, instead of ssh")
ap.add_argument("--auto-remote-socket", default="/run/autod/status.sock")
ap.add_argument("--port", type=int, default=8770)
ap.add_argument("--no-camera", action="store_true", help="the map alone: no camera panel, nothing asked of mediad")
ap.add_argument("--camera", help="a signalling server to take the video from, ws://HOST:PORT, instead of ssh")
ap.add_argument("--camera-port", type=int, help="local port mediad's signalling is forwarded to (default: --port + 1)")
ap.add_argument("--camera-remote-port", type=int, default=8443, help="mediad's signalling port on the robot")
ap.add_argument("--res", type=float, default=0.025, help="cell size asked of map.grid, metres")
ap.add_argument("--period", type=float, default=1.0, help="seconds between map.grid calls")
ap.add_argument("--open", action="store_true", help="open the page in the default browser")
args = ap.parse_args()

lock = threading.Lock()
live = {"state": None, "state_at": 0.0, "status": None, "grid": None, "version": 0, "grid_at": 0.0,
        "error": "connecting", "auto": None, "auto_at": 0.0}

sock_path = args.socket
auto_path = args.auto_socket
camera_url = "" if args.no_camera else (args.camera or "")
if not sock_path:
    tmp = tempfile.mkdtemp(prefix="mapview-")
    sock_path = os.path.join(tmp, "map.sock")
    auto_path = auto_path or os.path.join(tmp, "auto.sock")
    forwards = ["-L", f"{sock_path}:{args.remote_socket}", "-L", f"{auto_path}:{args.auto_remote_socket}"]
    if not args.no_camera and not args.camera:
        camera_port = args.camera_port or args.port + 1
        forwards += ["-L", f"127.0.0.1:{camera_port}:127.0.0.1:{args.camera_remote_port}"]
        camera_url = f"ws://127.0.0.1:{camera_port}"
    ssh = subprocess.Popen(["ssh", "-N", "-o", "BatchMode=yes", "-o", "ExitOnForwardFailure=yes",
                            "-o", "ServerAliveInterval=5", "-o", "StreamLocalBindUnlink=yes",
                            *forwards, args.host])

    def close_ssh():
        ssh.terminate()
        try:
            for f in (sock_path, os.path.join(tmp, "auto.sock")):
                if os.path.exists(f): os.unlink(f)
            os.rmdir(tmp)
        except OSError:
            pass
    atexit.register(close_ssh)
    for _ in range(100):
        if os.path.exists(sock_path) or ssh.poll() is not None: break
        time.sleep(0.1)
    if ssh.poll() is not None:
        sys.exit(f"ssh to {args.host} ended (is the robot on? is local port {args.camera_port or args.port + 1} free?)"
                 if camera_url and not args.camera else f"ssh to {args.host} ended (is the robot on?)")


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


def autos():
    """autod's status socket: a line of JSON four times a second. No autod, or one started without
    --status-socket, is not an error: the page just shows the map."""
    while True:
        if auto_path:
            try:
                s = socket.socket(socket.AF_UNIX); s.settimeout(5); s.connect(auto_path)
                for line in s.makefile("r"):
                    with lock: live["auto"] = json.loads(line); live["auto_at"] = time.time()
            except (OSError, ValueError):
                pass
        time.sleep(2)


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>Dukki</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
  :root { --bg:#1b1d21; --panel:rgba(27,29,33,.86); --ink:#e8e8e8; --dim:#a0a4ab; --unknown:#5a5e66; }
  html,body { margin:0; height:100%; background:var(--bg); color:var(--ink);
    font:13px/1.45 -apple-system, "Segoe UI", system-ui, sans-serif; overflow:hidden; }
  body { display:flex; }
  /* The map keeps the top left corner of the window in both layouts: the pointer arithmetic below
     takes the canvas to start at 0,0. */
  #map { position:relative; flex:1 1 0; min-width:0; min-height:0; }
  canvas { display:block; width:100%; height:100%; cursor:grab; }
  canvas.drag { cursor:grabbing; }
  #bar { position:absolute; left:12px; top:12px; background:var(--panel); padding:8px 12px; border-radius:8px;
    max-width:calc(100% - 48px); font-variant-numeric:tabular-nums; }
  #bar b { font-weight:600; }
  #bar .dim { color:var(--dim); }
  #lost { color:#ffb347; } #err { color:#ff7b72; } #auto { color:#ffd08a; }
  #keys { position:absolute; right:12px; bottom:12px; background:var(--panel); padding:6px; border-radius:8px; display:flex; gap:6px;
    flex-wrap:wrap; justify-content:flex-end; max-width:calc(100% - 110px); }
  button { font:inherit; color:var(--ink); background:#33373e; border:0; border-radius:6px; padding:5px 10px; cursor:pointer; }
  button.on { background:#2f6f4f; }
  button:hover { background:#454a53; } button.on:hover { background:#38825c; }
  #side { flex:0 0 clamp(320px, 38vw, 760px); min-height:0; background:#15171a; border-left:1px solid #2c3036;
    display:flex; flex-direction:column; overflow-y:auto; }
  body.nocam #side { display:none; }
  #side h2 { margin:0; font-size:13px; font-weight:600; }
  #camhead { display:flex; align-items:baseline; gap:10px; padding:10px 12px 8px; }
  #camstate { color:var(--dim); } #camstate.live { color:#7bd88f; } #camstate.bad { color:#ffb347; }
  /* The box has the upright picture's shape; a camera mounted a quarter turn off is turned back
     here, as mediad's console does it, since the robot does not rotate the pixels. */
  #vbox { position:relative; container-type:size; aspect-ratio:16/9; width:min(100%, calc(62vh * var(--shape, 1.7778)));
    margin:0 auto; background:#000; overflow:hidden; flex:none; }
  #vbox video { position:absolute; left:50%; top:50%; width:100cqw; height:100cqh; transform:translate(-50%,-50%); object-fit:contain; }
  #vbox video.t90 { width:100cqh; height:100cqw; transform:translate(-50%,-50%) rotate(90deg); }
  #vbox video.t270 { width:100cqh; height:100cqw; transform:translate(-50%,-50%) rotate(-90deg); }
  #vbox video.t180 { transform:translate(-50%,-50%) rotate(180deg); }
  #boxes { position:absolute; inset:0; width:100%; height:100%; pointer-events:none; }
  #boxes rect { fill:none; stroke-width:2.5; vector-effect:non-scaling-stroke; }
  #boxes .tag { stroke:none; }
  #boxes text { font-family:-apple-system, "Segoe UI", system-ui, sans-serif; font-weight:600; fill:#10141a; }
  #camline { padding:8px 12px 2px; font-variant-numeric:tabular-nums; }
  #camline .dim, #seen .dim { color:var(--dim); }
  #seenhead { padding:10px 12px 4px; color:var(--dim); }
  #seen { padding:0 12px 12px; display:grid; grid-template-columns:auto 1fr auto auto; gap:3px 12px; align-items:center;
    font-variant-numeric:tabular-nums; }
  #seen .sw { width:10px; height:10px; border-radius:2px; }
  #seen .old { opacity:.5; }
  @media (max-width: 820px) {
    body { flex-direction:column; }
    #side { flex:0 0 auto; max-height:52vh; border-left:0; border-top:1px solid #2c3036; }
    #vbox { width:min(100%, calc(34vh * var(--shape, 1.7778))); }
  }
</style></head><body>
<div id="map">
<canvas id="c"></canvas>
<div id="bar"><b id="stops">no map yet</b> <span id="mode"></span> <span id="lost"></span>
  <div class="dim" id="more"></div><div id="auto"></div><div id="err"></div></div>
<div id="keys"><button id="fit" title="F">Fit</button><button id="follow" title="Space">Follow</button>
  <button id="stopsb" class="on" title="S">Stops</button><button id="autob" class="on" title="A">Autonomy</button>
  <button id="thingsb" class="on" title="O">Things</button>
  <button id="camb" class="on" title="C">Camera</button><button id="clear" title="T">Clear trail</button></div>
</div>
<div id="side">
  <div id="camhead"><h2>Camera</h2><span id="camstate">off</span></div>
  <div id="vbox"><video id="video" autoplay muted playsinline></video><svg id="boxes" preserveAspectRatio="none"></svg></div>
  <div id="camline"><span id="now" class="dim">nothing seen yet</span></div>
  <div id="seenhead">Seen in the last two minutes</div>
  <div id="seen"><span class="dim" style="grid-column:1/-1">nothing</span></div>
</div>
<script>
const cv = document.getElementById('c'), ctx = cv.getContext('2d'), $ = id => document.getElementById(id);
let grid = null, img = null, state = null, status = null, age = 0, error = null, version = 0, fitted = false;
let trail = [], view = {cx: 0, cy: 0, ppm: 90}, follow = false, showStops = true, showAuto = true, showThings = true, auto = null;
const sx = x => cv.clientWidth / 2 + (x - view.cx) * view.ppm, sy = y => cv.clientHeight / 2 - (y - view.cy) * view.ppm;

function size() { const d = devicePixelRatio || 1; cv.width = cv.clientWidth * d; cv.height = cv.clientHeight * d; draw(); }
addEventListener('resize', size);
new ResizeObserver(size).observe($('map'));      // the camera panel coming and going resizes the map too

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
  // what autod is about, once its places are the map's
  const b = showAuto && auto && auto.on && auto.brain && auto.brain.in_map ? auto.brain : null;
  if (b) {
    for (const s of b.stops) {
      const x = sx(s.at[0]), y = sy(s.at[1]);
      if (s.drop) {
        ctx.strokeStyle = '#8e44ad'; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.arc(x, y, 0.2 * view.ppm, 0, 7); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(x - 5, y); ctx.lineTo(x + 5, y); ctx.stroke();
      } else {
        const heeded = s.age_s < 60;                      // the planner keeps off it for a minute
        ctx.strokeStyle = heeded ? 'rgba(192,57,43,' + (1 - 0.6 * s.age_s / 60) + ')' : 'rgba(192,57,43,.22)';
        ctx.lineWidth = 2; ctx.beginPath();
        ctx.moveTo(x - 4, y - 4); ctx.lineTo(x + 4, y + 4); ctx.moveTo(x - 4, y + 4); ctx.lineTo(x + 4, y - 4); ctx.stroke();
        if (heeded) { ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(x, y, 0.2 * view.ppm, 0, 7); ctx.stroke(); }
      }
    }
    ctx.strokeStyle = 'rgba(192,57,43,.7)'; ctx.lineWidth = 1.5;
    for (const f of b.failed) ctx.strokeRect(sx(f[0]) - 4, sy(f[1]) - 4, 8, 8);
    for (const [p, drop] of auto.hazards || []) {
      ctx.fillStyle = drop ? '#8e44ad' : '#ff5fa2'; ctx.beginPath(); ctx.arc(sx(p[0]), sy(p[1]), 2.5, 0, 7); ctx.fill();
    }
    if (b.visit) {                                        // whom it is walking up to, or greeting
      ctx.strokeStyle = '#7c3aed'; ctx.lineWidth = 2.5; ctx.setLineDash([5, 4]); ctx.beginPath();
      ctx.arc(sx(b.visit[0]), sy(b.visit[1]), 0.5 * view.ppm, 0, 7); ctx.stroke(); ctx.setLineDash([]);
    }
    if (b.route.length && pose) {
      const col = b.planned ? '#e67e22' : '#8d939c';
      ctx.strokeStyle = col; ctx.lineWidth = 2.5; ctx.setLineDash([7, 5]); ctx.beginPath(); ctx.moveTo(sx(pose.x), sy(pose.y));
      for (const p of b.route) ctx.lineTo(sx(p[0]), sy(p[1]));
      ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = col;
      for (const p of b.route.slice(0, -1)) { ctx.beginPath(); ctx.arc(sx(p[0]), sy(p[1]), 3, 0, 7); ctx.fill(); }
      const g = b.route[b.route.length - 1];
      ctx.lineWidth = 2.5; ctx.beginPath(); ctx.arc(sx(g[0]), sy(g[1]), 7, 0, 7); ctx.stroke();
      ctx.beginPath(); ctx.arc(sx(g[0]), sy(g[1]), 2.5, 0, 7); ctx.fill();
    }
  }
  // where the things the camera has named are, as autod remembers them (autod --remember)
  if (showThings && auto && auto.on && auto.things) {
    ctx.font = '12px -apple-system, system-ui, sans-serif'; ctx.textBaseline = 'middle';
    for (const t of auto.things) {
      const x = sx(t.at[0]), y = sy(t.at[1]), r = 6;
      // a thing that moves about fades over the five minutes it is kept; one that does not stays
      const a = t.moves ? Math.max(0.3, 1 - 0.7 * t.age_s / 300) : 1, rgb = t.moves ? '124,58,237' : '14,116,144';
      ctx.fillStyle = 'rgba(' + rgb + ',' + a + ')'; ctx.strokeStyle = 'rgba(255,255,255,' + a + ')'; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(x, y - r); ctx.lineTo(x + r, y); ctx.lineTo(x, y + r); ctx.lineTo(x - r, y); ctx.closePath();
      ctx.fill(); ctx.stroke();
      const label = t.label + (view.ppm > 110 ? ' ×' + t.seen : ''), w = ctx.measureText(label).width;
      ctx.fillStyle = 'rgba(255,255,255,' + 0.8 * a + ')'; ctx.fillRect(x + r + 2, y - 8, w + 6, 16);
      ctx.fillStyle = 'rgba(' + rgb + ',' + a + ')'; ctx.fillText(label, x + r + 5, y);
    }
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
  let a = '';
  if (showAuto && auto && auto.on && auto.brain) {
    const b = auto.brain, c = auto.cmd || [0, 0, 0], said = [b.state.replace(/([a-z])([A-Z])/g, '$1 $2').toLowerCase()];
    if (b.visit) said[0] = (b.state === 'Greet' ? 'greeting the ' : 'walking up to the ') + (auto.visiting || 'somebody');
    if (b.route.length) {
      let m = 0, at = state && state.pose ? [state.pose.x, state.pose.y] : b.route[0];
      for (const p of b.route) { m += Math.hypot(p[0] - at[0], p[1] - at[1]); at = p; }
      said.push((b.planned ? 'route ' : 'straight line ') + m.toFixed(1) + ' m' + (b.route.length > 1 ? ', ' + b.route.length + ' legs' : ''));
    }
    if (b.turn) said.push(b.turn === 'walked' ? 'turning as it walks' : 'turning on the spot');
    if (Math.abs(c[0]) > 0.005 || Math.abs(c[2]) > 0.005) said.push('asks ' + c[0].toFixed(2) + ' m/s' + (Math.abs(c[2]) > 0.05 ? ', ' + c[2].toFixed(1) + ' rad/s' : ''));
    said.push(auto.age_s == null || auto.age_s > 1.5 ? 'way ahead unseen' : auto.ahead_m == null ? 'way ahead clear'
      : (auto.drop_ahead ? 'floor ends ' : 'something ') + auto.ahead_m.toFixed(2) + ' m ahead');
    if (auto.drop_caution != null && !auto.drop_ahead)
      said.push('floor may end ahead: slow' + (auto.drop_caution > 0 ? ', bearing left' : auto.drop_caution < 0 ? ', bearing right' : ''));
    if (b.fix !== 'known') said.push('map: ' + b.fix);
    const heeded = b.stops.filter(s => !s.drop && s.age_s < 60).length, drops = b.stops.filter(s => s.drop).length;
    if (heeded) said.push('keeping off ' + heeded + (heeded === 1 ? ' stop' : ' stops'));
    if (drops) said.push(drops + (drops === 1 ? ' drop' : ' drops'));
    said.push('energy ' + (100 * b.energy).toFixed(0) + ' %');
    a = 'on its own: ' + said.join('  ·  ') + (autoAge > 2 ? '  (' + autoAge.toFixed(0) + ' s old: held, or not walking)' : '');
  } else if (showAuto && auto && auto.on === false) a = 'autonomy off';
  $('auto').textContent = a;
  const un = status && status.unavailable;
  $('err').textContent = error ? error : un ? 'mapd: ' + un : age > 3 ? 'no pose for ' + age.toFixed(0) + ' s' : '';
}

async function pollState() {
  try {
    const r = await fetch('/state'); const j = await r.json();
    state = j.state; status = j.status; age = j.age_s; error = j.error;
    if (j.auto && auto && j.auto.seq === auto.seq) { if (!autoSince) autoSince = performance.now(); } else autoSince = 0;
    auto = j.auto_age_s > 3 ? null : j.auto;          // autod gone: nothing to show
    autoAge = autoSince ? (performance.now() - autoSince) / 1000 : 0;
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

let autoSince = 0, autoAge = 0;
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
function setAuto(v) { showAuto = v; $('autob').classList.toggle('on', v); text(); draw(); }
function setThings(v) { showThings = v; $('thingsb').classList.toggle('on', v); draw(); }
$('fit').onclick = () => { setFollow(false); fit(); };
$('follow').onclick = () => setFollow(!follow);
$('stopsb').onclick = () => setStops(!showStops);
$('autob').onclick = () => setAuto(!showAuto);
$('thingsb').onclick = () => setThings(!showThings);
$('clear').onclick = () => { trail = []; draw(); };
addEventListener('keydown', e => {
  if (e.key === 'f') { setFollow(false); fit(); } else if (e.key === ' ') { e.preventDefault(); setFollow(!follow); }
  else if (e.key === 's') setStops(!showStops); else if (e.key === 'a') setAuto(!showAuto);
  else if (e.key === 'o') setThings(!showThings);
  else if (e.key === 't') { trail = []; draw(); }
  else if (e.key === 'c') setCam(!cam.want);
});

// ── the camera, and what the detectors see in it ──────────────────────────────
//
// mediad's video is a WebRTC stream offered through its signalling server (the protocol of
// GStreamer's webrtcsink: welcome, list, startSession, then offer, answer and candidates as `peer`
// messages). mediad opens a data channel on every session, and on it come `media.video` (how far the
// camera is mounted from upright) and, from each detector whose overlay is on, `media.detections`:
// boxes in the upright picture's pixels, each with a label and a score. This page asks for the
// video and listens; it sends nothing else down the channel.
const CAMERA = "__CAMERA__";
const cam = {want: !!CAMERA, ws: null, pc: null, session: null, starting: false, live: false, retry: 0,
             sets: new Map(), seen: new Map(), looks: [], frames: 0, fps: 0};
const BOX_STALE_MS = 2500, SEEN_KEEP_MS = 120000;
const ANIMALS = new Set(['cat', 'dog', 'bird', 'horse', 'sheep', 'cow', 'teddy bear']);
const colour = label => label === 'person' ? '#ffb000' : ANIMALS.has(label) ? '#4dd0a7' : label === 'duck' ? '#ffe066' : '#7fb3ff';

function camState(text, cls) { const e = $('camstate'); e.textContent = text; e.className = cls || ''; }

function camClose() {
  const {ws, pc, session} = cam;
  cam.ws = cam.pc = cam.session = null; cam.starting = false; cam.live = false;
  if (ws) { ws.onclose = ws.onmessage = null;
    if (session && ws.readyState === 1) ws.send(JSON.stringify({type: 'endSession', sessionId: session}));
    ws.close(); }
  if (pc) pc.close();
  $('video').srcObject = null;
  for (const set of cam.sets.values()) clearTimeout(set.stale);
  cam.sets.clear(); drawBoxes();
}

function camRetry(why) {
  camClose(); camState(why, 'bad');
  clearTimeout(cam.retry);
  if (cam.want) cam.retry = setTimeout(camOpen, 3000);
}

function camOpen() {
  clearTimeout(cam.retry);
  if (!cam.want || cam.ws) return;
  camState('connecting');
  const ws = cam.ws = new WebSocket(CAMERA);
  const send = m => { if (ws.readyState === 1) ws.send(JSON.stringify(m)); };
  ws.onclose = () => { if (cam.ws === ws) camRetry(cam.live ? 'the camera link closed; trying again' : 'no answer from the camera daemon; trying again'); };
  ws.onmessage = async ev => {
    if (cam.ws !== ws) return;
    try {
      const m = JSON.parse(ev.data);
      if (m.type === 'welcome' || m.type === 'peerStatusChanged') { if (!cam.session && !cam.starting) send({type: 'list'}); }
      else if (m.type === 'list') {
        if (cam.session || cam.starting) return;
        const producers = m.producers || [];
        if (!producers.length) { camState('the camera daemon has no video yet', 'bad'); setTimeout(() => send({type: 'list'}), 2000); return; }
        cam.starting = true;                       // no offer from here: the producer offers, this page answers
        send({type: 'startSession', peerId: producers[0].id});
      } else if (m.type === 'sessionStarted') {
        cam.starting = false; cam.session = m.sessionId; camState('waiting for video');
        const pc = cam.pc = new RTCPeerConnection();
        pc.ontrack = e => { if (e.track.kind === 'video') $('video').srcObject = e.streams[0] || new MediaStream([e.track]); };
        pc.onicecandidate = e => { if (e.candidate) send({type: 'peer', sessionId: cam.session,
          ice: {candidate: e.candidate.candidate, sdpMLineIndex: e.candidate.sdpMLineIndex}}); };
        pc.onconnectionstatechange = () => {
          if (cam.pc !== pc) return;
          if (pc.connectionState === 'connected') { cam.live = true; camState('live', 'live'); }
          else if (pc.connectionState === 'failed' || pc.connectionState === 'closed') camRetry('the video stopped; trying again');
        };
        pc.ondatachannel = e => {
          const ch = e.channel;
          ch.onopen = () => ch.send(JSON.stringify({jsonrpc: '2.0', id: 1, method: 'media.video', params: {}}));
          ch.onmessage = msg => { try { onControl(JSON.parse(msg.data)); } catch (err) {} };
        };
      } else if (m.type === 'peer' && cam.pc) {
        if (m.sdp) {
          await cam.pc.setRemoteDescription(m.sdp);
          const answer = await cam.pc.createAnswer();
          await cam.pc.setLocalDescription(answer);
          send({type: 'peer', sessionId: cam.session, sdp: {type: 'answer', sdp: answer.sdp}});
        } else if (m.ice && m.ice.candidate) {
          await cam.pc.addIceCandidate({candidate: m.ice.candidate, sdpMLineIndex: m.ice.sdpMLineIndex}).catch(() => {});
        }
      } else if (m.type === 'endSession') camRetry('the robot ended the video; trying again');
      else if (m.type === 'error') camState('camera daemon: ' + (m.details || 'error'), 'bad');
    } catch (err) { camRetry('camera: ' + err.message); }
  };
}

function onControl(m) {
  if (m.method === 'media.video') onVideoInfo(m.params || {});
  else if (m.id === 1 && m.result) onVideoInfo(m.result);
  else if (m.method === 'media.detections') onDetections(m.params || {});
}

function onVideoInfo({width, height, rotate}) {
  if (!width || !height) return;
  const turn = (((rotate || 0) % 360) + 360) % 360, side = turn === 90 || turn === 270;
  $('vbox').style.aspectRatio = side ? height + ' / ' + width : width + ' / ' + height;
  $('vbox').style.setProperty('--shape', side ? height / width : width / height);   // a tall picture is kept to the window's height
  $('video').className = turn ? 't' + turn : '';
}

function onDetections({source, width, height, boxes, took_ms}) {
  const key = source || 'duck', before = cam.sets.get(key), now = performance.now();
  if (before) clearTimeout(before.stale);
  // Boxes expire: a detector that has stopped must not leave its last dog painted on the video.
  const stale = setTimeout(() => { cam.sets.delete(key); drawBoxes(); }, BOX_STALE_MS);
  cam.sets.set(key, {width, height, boxes: boxes || [], took_ms, stale});
  cam.looks.push(now); while (cam.looks.length && now - cam.looks[0] > 5000) cam.looks.shift();
  for (const b of boxes || []) {
    const label = b.label || key, was = cam.seen.get(label);
    cam.seen.set(label, {last: now, score: b.score, best: Math.max(b.score || 0, was ? was.best : 0), looks: (was ? was.looks : 0) + 1});
  }
  drawBoxes(); drawSeen();
}

const NS = 'http://www.w3.org/2000/svg';
function el(name, attrs, style) { const e = document.createElementNS(NS, name); for (const k in attrs) e.setAttribute(k, attrs[k]); Object.assign(e.style, style || {}); return e; }

function drawBoxes() {
  const svg = $('boxes'); svg.replaceChildren();
  const counts = new Map(); let took = 0, any = false;
  for (const [source, set] of cam.sets) {
    if (!set.width || !set.height) continue;
    any = true; took = Math.max(took, set.took_ms || 0);
    svg.setAttribute('viewBox', '0 0 ' + set.width + ' ' + set.height);
    // Text is drawn in the picture's pixels, so it is sized by how big the picture is on the page.
    const k = set.width / Math.max(1, $('vbox').clientWidth), fs = 13 * k, pad = 4 * k;
    for (const b of set.boxes) {
      const label = b.label || source, c = colour(label);
      counts.set(label, (counts.get(label) || 0) + 1);
      const x0 = Math.max(0, b.x0), y0 = Math.max(0, b.y0), x1 = Math.min(set.width, b.x1), y1 = Math.min(set.height, b.y1);
      svg.appendChild(el('rect', {x: x0, y: y0, width: Math.max(0, x1 - x0), height: Math.max(0, y1 - y0)}, {stroke: c}));
      const words = label + (b.score != null ? ' ' + b.score.toFixed(2) : ''), tw = words.length * fs * 0.58 + 2 * pad, th = fs + 2 * pad;
      const ty = y0 > th ? y0 - th : y0;                    // above the box, or inside it at the top of the picture
      svg.appendChild(el('rect', {x: x0, y: ty, width: tw, height: th, class: 'tag'}, {fill: c}));
      const t = el('text', {x: x0 + pad, y: ty + th - pad * 1.4}, {fontSize: fs + 'px'}); t.textContent = words; svg.appendChild(t);
    }
  }
  const parts = [...counts].map(([what, n]) => n + ' ' + what);
  const rate = cam.looks.length > 1 ? (cam.looks.length - 1) / ((cam.looks[cam.looks.length - 1] - cam.looks[0]) / 1000) : 0;
  $('now').className = any ? '' : 'dim';
  $('now').textContent = !any ? (cam.live ? 'no detector is sending (is its overlay on?)' : 'nothing seen yet')
    : (parts.length ? 'Now: ' + parts.join(', ') : 'Now: nothing') + '  ·  look ' + took.toFixed(0) + ' ms'
      + (rate ? '  ·  ' + rate.toFixed(1) + ' looks a second' : '') + (cam.fps ? '  ·  video ' + cam.fps + ' fps' : '');
}

function drawSeen() {
  const now = performance.now(), box = $('seen'); box.replaceChildren();
  for (const [label, s] of cam.seen) if (now - s.last > SEEN_KEEP_MS) cam.seen.delete(label);
  const rows = [...cam.seen].sort((a, b) => b[1].last - a[1].last);
  if (!rows.length) { const e = document.createElement('span'); e.className = 'dim'; e.style.gridColumn = '1/-1'; e.textContent = 'nothing'; box.appendChild(e); return; }
  for (const [label, s] of rows) {
    const ago = (now - s.last) / 1000, old = ago > BOX_STALE_MS / 1000 ? ' old' : '';
    const cells = [['sw', ''], ['', label], ['dim', 'best ' + s.best.toFixed(2) + ', ' + s.looks + (s.looks === 1 ? ' look' : ' looks')],
                   ['', ago < 1.5 ? 'now' : ago < 90 ? ago.toFixed(0) + ' s ago' : (ago / 60).toFixed(0) + ' min ago']];
    for (const [cls, words] of cells) { const e = document.createElement('span'); e.className = (cls + old).trim(); e.textContent = words;
      if (cls === 'sw') e.style.background = colour(label); box.appendChild(e); }
  }
}

function setCam(v) {
  cam.want = v && !!CAMERA; $('camb').classList.toggle('on', cam.want); document.body.classList.toggle('nocam', !cam.want);
  if (cam.want) camOpen(); else { clearTimeout(cam.retry); camClose(); camState('off'); }
}
$('camb').onclick = () => setCam(!cam.want);
setInterval(() => {                                  // the list ages, and the video's rate is counted, once a second
  const q = $('video').getVideoPlaybackQuality ? $('video').getVideoPlaybackQuality().totalVideoFrames : 0;
  cam.fps = cam.live ? Math.max(0, q - cam.frames) : 0; cam.frames = q;
  drawSeen(); if (cam.sets.size || cam.live) drawBoxes();
}, 1000);
addEventListener('resize', drawBoxes);
if (CAMERA) setCam(true); else { $('camb').hidden = true; document.body.classList.add('nocam'); }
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
            self.send(PAGE.replace("__CAMERA__", camera_url), "text/html; charset=utf-8")
        elif path == "/state":
            with lock:
                body = json.dumps({"state": live["state"], "status": live["status"], "error": live["error"],
                                   "age_s": round(time.time() - live["state_at"], 1) if live["state_at"] else 0,
                                   "version": live["version"], "auto": live["auto"],
                                   "auto_age_s": round(time.time() - live["auto_at"], 1) if live["auto_at"] else 99})
            self.send(body, "application/json")
        elif path == "/grid":
            with lock:
                body = json.dumps({"grid": live["grid"], "version": live["version"]})
            self.send(body, "application/json")
        else:
            self.send_error(404)


for target in (poses, grids, autos):
    threading.Thread(target=target, daemon=True).start()
server = http.server.ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
url = f"http://127.0.0.1:{args.port}"
print(f"map viewer on {url}  (Ctrl-C to stop)" + (f"; camera through {camera_url}" if camera_url else "; no camera"), flush=True)
if args.open: webbrowser.open(url)
try:
    server.serve_forever()
except KeyboardInterrupt:
    pass
