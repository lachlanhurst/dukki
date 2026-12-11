"""A stand-in for mediad's camera, for working on map_view.py's camera panel with no robot.

    python3 scripts/policy/camera_feed.py                 then open http://127.0.0.1:8772/ and leave it open
    python3 scripts/policy/map_view.py --socket /tmp/feed/map.sock --camera ws://127.0.0.1:8772

One port does two things. Over WebSocket it is a signalling server speaking what mediad's speaks
(GStreamer's webrtcsink protocol: welcome, setPeerStatus, list, startSession, peer, endSession).
Over plain HTTP it serves a page that plays the part of the robot: opened in a browser tab, it
registers as the producer, draws a made-up room with a person and a dog walking about, offers that
as video to whoever asks, and sends `media.video` and, twice a second, `media.detections` on a data
channel it opens, in the shapes mediad sends them. --rotate makes it a camera mounted off upright.

It checks the page against this file's reading of the protocol, not against mediad: the real test
is the robot. A browser slows a tab it is not showing, so with the producer tab in the background
the video runs at about a frame a second. Python's standard library only.
"""
import argparse, base64, hashlib, http.server, json, struct, threading, uuid

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--port", type=int, default=8772)
ap.add_argument("--rotate", type=int, default=0, choices=[0, 90, 180, 270], help="the mount turn media.video reports")
args = ap.parse_args()

lock = threading.Lock()
peers = {}        # id -> Peer
sessions = {}     # session id -> (consumer id, producer id)


class Peer:
    def __init__(self, handler):
        self.id = str(uuid.uuid4())
        self.handler = handler
        self.producer = False
        self.meta = {}
        self.out = threading.Lock()

    def send(self, message):
        data = json.dumps(message).encode()
        head = bytes([0x81]) + (bytes([len(data)]) if len(data) < 126 else
                                bytes([126]) + struct.pack(">H", len(data)) if len(data) < 65536 else
                                bytes([127]) + struct.pack(">Q", len(data)))
        try:
            with self.out:
                self.handler.wfile.write(head + data); self.handler.wfile.flush()
        except OSError:
            pass


def other(session, me):
    pair = sessions.get(session)
    if not pair: return None
    return peers.get(pair[1] if pair[0] == me else pair[0])


def handle(peer, m):
    kind = m.get("type")
    with lock:
        if kind == "setPeerStatus":
            peer.producer = "producer" in m.get("roles", []); peer.meta = m.get("meta", {})
            for p in peers.values():
                p.send({"type": "peerStatusChanged", "peerId": peer.id, "roles": m.get("roles", []), "meta": peer.meta})
        elif kind == "list":
            peer.send({"type": "list", "producers": [{"id": p.id, "meta": p.meta} for p in peers.values() if p.producer]})
        elif kind == "startSession":
            producer = peers.get(m.get("peerId"))
            if not producer or not producer.producer:
                peer.send({"type": "error", "details": "no such producer"}); return
            session = str(uuid.uuid4()); sessions[session] = (peer.id, producer.id)
            peer.send({"type": "sessionStarted", "peerId": producer.id, "sessionId": session})
            producer.send({"type": "startSession", "peerId": peer.id, "sessionId": session})
        elif kind == "peer":
            to = other(m.get("sessionId"), peer.id)
            if to: to.send(m)
        elif kind == "endSession":
            to = other(m.get("sessionId"), peer.id)
            sessions.pop(m.get("sessionId"), None)
            if to: to.send({"type": "endSession", "sessionId": m.get("sessionId")})


def gone(peer):
    with lock:
        peers.pop(peer.id, None)
        for session, pair in list(sessions.items()):
            if peer.id in pair:
                to = other(session, peer.id); sessions.pop(session)
                if to: to.send({"type": "endSession", "sessionId": session})


PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>stand-in camera</title>
<style>body { margin:16px; background:#1b1d21; color:#e8e8e8; font:13px/1.5 -apple-system, system-ui, sans-serif; }
canvas { width:640px; max-width:100%; border:1px solid #444; display:block; margin:10px 0; }</style></head><body>
<b>Stand-in camera.</b> Leave this tab open: it is the robot's side of the video. <span id="st">starting</span>
<canvas id="c" width="1280" height="720"></canvas>
<script>
const ROTATE = __ROTATE__, W = 1280, H = 720, cv = document.getElementById('c'), g = cv.getContext('2d');
const say = t => document.getElementById('st').textContent = t;
// A room: a person who walks across it, a dog that trots along the floor, a cup that stays put.
const things = [
  {label: 'person', w: 230, h: 520, y: 150, x: t => 200 + 380 * (1 + Math.sin(t / 5)), col: '#c8553d'},
  {label: 'dog', w: 300, h: 190, y: 500, x: t => 480 + 420 * Math.sin(t / 3.1 + 1), col: '#b08d57'},
  {label: 'cup', w: 60, h: 80, y: 330, x: () => 1090, col: '#5a8fd0'},
];
const t0 = performance.now(), clock = () => (performance.now() - t0) / 1000;
function paint() {
  const t = clock();
  g.fillStyle = '#cfc9bd'; g.fillRect(0, 0, W, H);
  g.fillStyle = '#9a8f7d'; g.fillRect(0, 470, W, H - 470);
  g.fillStyle = '#eef5ff'; g.fillRect(430, 60, 420, 240);
  g.fillStyle = '#5b4a3a'; g.fillRect(1040, 410, 170, 20);
  for (const s of things) {
    const x = s.x(t);
    g.fillStyle = s.col; g.beginPath(); g.roundRect(x, s.y, s.w, s.h, 40); g.fill();
    g.fillStyle = '#fff'; g.font = '600 30px sans-serif'; g.fillText(s.label, x + 16, s.y + 44);
  }
  g.fillStyle = '#222'; g.font = '26px monospace'; g.fillText('stand-in camera  ' + t.toFixed(1) + ' s', 20, 36);
}
setInterval(paint, 48); paint();
const stream = cv.captureStream(21);

// A box in the camera's frame, in the picture turned upright (clockwise by ROTATE), as mediad sends it.
function upright(x0, y0, x1, y1) {
  return ROTATE === 90 ? [H - y1, x0, H - y0, x1] : ROTATE === 270 ? [y0, W - x1, y1, W - x0]
       : ROTATE === 180 ? [W - x1, H - y1, W - x0, H - y0] : [x0, y0, x1, y1];
}

const sessionsOpen = new Map();
function looks(channel) {
  // What mediad's overlay sends for the things detector: boxes in the upright picture's pixels.
  // A little loose around each thing, and the cup is missed in one look out of three.
  const t = clock(), boxes = [];
  for (const s of things) {
    if (s.label === 'cup' && Math.random() < 0.33) continue;
    const x = s.x(t) + 14 * (Math.random() - 0.5), y = s.y + 14 * (Math.random() - 0.5);
    const [x0, y0, x1, y1] = upright(x, y, x + s.w, y + s.h);
    boxes.push({x0, y0, x1, y1, score: 0.45 + 0.5 * Math.random(), label: s.label});
  }
  const side = ROTATE === 90 || ROTATE === 270;
  channel.send(JSON.stringify({jsonrpc: '2.0', method: 'media.detections',
    params: {source: 'things', width: side ? H : W, height: side ? W : H, took_ms: 15 + 12 * Math.random(), boxes}}));
}

const ws = new WebSocket('ws://' + location.host);
const send = m => ws.send(JSON.stringify(m));
ws.onclose = () => say('the signalling server went away');
ws.onmessage = async ev => {
  const m = JSON.parse(ev.data);
  if (m.type === 'welcome') { send({type: 'setPeerStatus', roles: ['producer'], meta: {name: 'stand-in'}}); say('registered; waiting for a viewer'); }
  else if (m.type === 'startSession') {
    const pc = new RTCPeerConnection(), id = m.sessionId;
    sessionsOpen.set(id, pc);
    for (const track of stream.getTracks()) pc.addTrack(track, stream);
    const channel = pc.createDataChannel('control');
    const video = {width: W, height: H, rotate: ROTATE};
    let timer = 0;
    channel.onopen = () => { channel.send(JSON.stringify({jsonrpc: '2.0', method: 'media.video', params: video}));
      timer = setInterval(() => { if (channel.readyState === 'open') looks(channel); }, 500); };
    channel.onmessage = e => { const q = JSON.parse(e.data);
      if (q.method === 'media.video') channel.send(JSON.stringify({jsonrpc: '2.0', id: q.id, result: video})); };
    channel.onclose = () => clearInterval(timer);
    pc.onicecandidate = e => { if (e.candidate) send({type: 'peer', sessionId: id, ice: {candidate: e.candidate.candidate, sdpMLineIndex: e.candidate.sdpMLineIndex}}); };
    pc.onconnectionstatechange = () => say('viewer: ' + pc.connectionState);
    const offer = await pc.createOffer(); await pc.setLocalDescription(offer);
    send({type: 'peer', sessionId: id, sdp: {type: 'offer', sdp: offer.sdp}});
  } else if (m.type === 'peer') {
    const pc = sessionsOpen.get(m.sessionId); if (!pc) return;
    if (m.sdp) await pc.setRemoteDescription(m.sdp);
    else if (m.ice && m.ice.candidate) await pc.addIceCandidate({candidate: m.ice.candidate, sdpMLineIndex: m.ice.sdpMLineIndex}).catch(() => {});
  } else if (m.type === 'endSession') {
    const pc = sessionsOpen.get(m.sessionId); if (pc) pc.close(); sessionsOpen.delete(m.sessionId); say('viewer left; waiting for another');
  }
};
</script></body></html>
"""


class Handler(http.server.BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.headers.get("Upgrade", "").lower() == "websocket":
            return self.websocket()
        if self.path.split("?")[0] != "/":
            return self.send_error(404)
        body = PAGE.replace("__ROTATE__", str(args.rotate)).encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers(); self.wfile.write(body)

    def websocket(self):
        key = self.headers.get("Sec-WebSocket-Key", "")
        accept = base64.b64encode(hashlib.sha1((key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11").encode()).digest()).decode()
        self.send_response(101)
        self.send_header("Upgrade", "websocket"); self.send_header("Connection", "Upgrade")
        self.send_header("Sec-WebSocket-Accept", accept)
        self.end_headers()
        self.close_connection = True
        peer = Peer(self)
        with lock: peers[peer.id] = peer
        peer.send({"type": "welcome", "peerId": peer.id})
        try:
            while True:
                text = self.frame()
                if text is None: break
                handle(peer, json.loads(text))
        except (OSError, ValueError, struct.error):
            pass
        finally:
            gone(peer)

    def frame(self):
        """The next text message, or None when the other side closes. Browsers mask what they send
        and send a message of this size whole, so continuation frames are not put together."""
        while True:
            head = self.rfile.read(2)
            if len(head) < 2: return None
            op, n = head[0] & 0x0F, head[1] & 0x7F
            if n == 126: n = struct.unpack(">H", self.rfile.read(2))[0]
            elif n == 127: n = struct.unpack(">Q", self.rfile.read(8))[0]
            mask = self.rfile.read(4) if head[1] & 0x80 else b"\0\0\0\0"
            data = bytes(b ^ mask[i % 4] for i, b in enumerate(self.rfile.read(n)))
            if op == 8: return None
            if op == 9: self.wfile.write(bytes([0x8A, len(data)]) + data); self.wfile.flush(); continue
            if op == 1: return data.decode()


server = http.server.ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
print(f"stand-in camera: open http://127.0.0.1:{args.port}/ and leave it open; viewers use ws://127.0.0.1:{args.port}", flush=True)
try:
    server.serve_forever()
except KeyboardInterrupt:
    pass
