"""Phone-friendly web console (standard library only).

Open http://<pi-address>:8080 on a phone on the same Wi-Fi.
"""

from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from .camera import CameraStreamer
from .config import JOINT_NAMES, NEUTRAL_POSE, Gait, clamp
from .controller import ACTIONS, Controller
from .sound import MOOD_LABELS, MOODS, speaker_present
from .system import System, SystemError_
from .terminal import accept_key, login_user_ok, serve_terminal

STATIC = Path(__file__).with_name("static")
STATIC_TYPES = {".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}

LABELS = {
    "walk": "歩く", "turn": "回る", "jump": "ジャンプ", "swing": "ゆらゆら", "updown": "屈伸",
    "sit": "すわる", "home": "ホーム", "bend": "かたむく", "shake_leg": "足ふり",
    "moonwalk": "ムーンウォーク", "head_turn": "首を向ける", "head_shake": "首ふり",
    "look_around": "見まわす",
    "talk": "しゃべる", "laugh": "笑う", "sing": "うたう", "think": "考える", "happy": "よろこぶ",
    "sleepy": "ねむい", "yawn": "あくび", "quack": "クワッ", "chatter": "ぺちゃくちゃ",
    "curious": "首をかしげる", "preen": "毛づくろい", "happy_waddle": "よちよち",
    "stretch": "のび", "dance": "ダンス", "peck": "ついばむ",
}
JOINT_JA = ["左脚", "右脚", "左足", "右足", "首"]

PAGE = """<!DOCTYPE html><html lang="ja"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Flashduck</title><style>
:root{color-scheme:light dark;--bg:light-dark(#fff,#141518);--ink:light-dark(#16181d,#eceae6);
--card:light-dark(#f2f1ef,#1f2024);--acc:#2f5fd0;--red:#d8342a}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);
font:16px/1.5 system-ui,sans-serif;padding:16px;max-width:720px;margin-inline:auto}
h1{font-size:28px;margin:0 0 4px}h2{font-size:18px;margin:24px 0 8px}
#st{color:#888;font-size:14px;min-height:1.5em}
.pad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:330px;margin:auto}
button{font:inherit;min-height:52px;border:0;border-radius:12px;background:var(--card);
color:var(--ink);cursor:pointer;touch-action:manipulation;user-select:none}
button:active,button.on{background:var(--acc);color:#fff}
.stop{background:var(--red);color:#fff;font-weight:700}
.grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(120px,1fr));gap:8px}
.row{display:grid;grid-template-columns:4em 1fr 3em 7em;gap:8px;align-items:center;margin:6px 0}
.row .t{display:flex;gap:4px}.row .t button{min-height:40px;flex:1}
input[type=range]{width:100%}label{font-size:14px}
.gait{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:8px}
.gait input{width:100%;font:inherit;padding:8px;border-radius:8px;border:1px solid #8884}
.nav{display:flex;gap:16px;font-size:15px;margin:0 0 4px}.nav a{color:var(--acc)}
.cam-box{position:relative;aspect-ratio:4/3;background:#0f1116;border-radius:14px;overflow:hidden;display:flex;align-items:center;justify-content:center}
.cam-box img{width:100%;height:100%;object-fit:contain;display:block;transition:transform .15s}
.cam-msg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;padding:16px;text-align:center;color:#9aa0ac;font-size:14px;pointer-events:none}
.cam-bar{display:flex;gap:8px;margin-top:8px}.cam-bar button{min-height:42px;flex:1;font-size:14px}
</style></head><body>
<h1>Flashduck</h1><nav class="nav"><a href="/settings">設定</a><a href="/terminal">ターミナル</a></nav><div id="st">接続中…</div>
<section id="camSec" hidden>
<h2>カメラ</h2>
<div class="cam-box" id="camBox"><img id="camImg" alt="カメラ映像" hidden><div class="cam-msg" id="camMsg">カメラを読み込み中…</div></div>
<div class="cam-bar"><button id="camPlay">一時停止</button><button id="camRot">回転</button><button id="camMir">左右反転</button><button id="camSnap">写真保存</button></div>
</section>
<h2>移動（押している間うごく）</h2>
<div class="pad"><span></span><button data-d="1,1">前</button><span></span>
<button data-d="2,1">左回り</button><button class="stop" id="stop">停止</button><button data-d="2,-1">右回り</button>
<span></span><button data-d="1,-1">後ろ</button><span></span></div>
<h2>動作</h2><div class="grid" id="acts"></div>
<h2>調整（トリム）</h2><div id="joints"></div>
<button id="neutral" style="width:100%;margin-top:8px">ホーン取付用の中立位置（脚・足90° / 首135°）</button>
<h2>歩き方</h2><div class="gait" id="gait"></div>
<button id="save" style="width:100%;margin-top:12px">設定を保存</button>
<script>
{
const LABELS=__LABELS__, ACTS=__ACTS__, JN=__JN__, JJ=__JJ__, NEU=__NEU__;
const post=(u,b)=>fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(b||{})}).then(r=>r.json()).catch(()=>({}));
const st=document.getElementById('st');
document.getElementById('acts').innerHTML=ACTS.map(a=>`<button data-a="${a}">${LABELS[a]||a}</button>`).join('');
document.getElementById('acts').addEventListener('click',e=>{const a=e.target.dataset.a;if(a)post('/api/action',{name:a,steps:2})});
document.querySelectorAll('[data-d]').forEach(b=>{const [m,d]=b.dataset.d.split(',').map(Number);
 const on=e=>{e.preventDefault();b.classList.add('on');post('/api/drive',{mode:m,direction:d})};
 const off=()=>{if(!b.classList.contains('on'))return;b.classList.remove('on');post('/api/drive',{mode:0})};
 b.addEventListener('pointerdown',on);['pointerup','pointerleave','pointercancel'].forEach(t=>b.addEventListener(t,off))});
document.getElementById('stop').addEventListener('click',()=>post('/api/stop'));
const jd=document.getElementById('joints');
jd.innerHTML=JN.map((n,i)=>`<div class="row"><label>${JJ[i]}</label><input type="range" min="0" max="180" value="${NEU[i]}" data-j="${i}"><span id="a${i}">${NEU[i]}</span><span class="t"><button data-t="${i},-1">−</button><b id="t${i}" style="min-width:2em;text-align:center">0</b><button data-t="${i},1">＋</button></span></div>`).join('');
jd.addEventListener('input',e=>{const j=e.target.dataset.j;if(j===undefined)return;document.getElementById('a'+j).textContent=e.target.value;post('/api/jog',{joint:+j,angle:+e.target.value})});
jd.addEventListener('click',e=>{const t=e.target.dataset.t;if(!t)return;const [j,d]=t.split(',').map(Number);const el=document.getElementById('t'+j);const v=+el.textContent+d;el.textContent=v;post('/api/trim',{joint:j,value:v})});
document.getElementById('neutral').addEventListener('click',()=>post('/api/neutral'));
const GK={hip_offset:'内股',hip_amp:'腰の振り幅',foot_amp:'歩幅',phase_deg:'位相',speed:'1歩(ms)',head_swing:'頭の振り'};
const gd=document.getElementById('gait');
document.getElementById('save').addEventListener('click',()=>{const g={};gd.querySelectorAll('input').forEach(i=>g[i.name]=+i.value);post('/api/gait',g).then(()=>post('/api/save')).then(()=>st.textContent='保存しました')});
const tick=()=>fetch('/api/status').then(r=>r.json()).then(s=>{
 st.textContent=s.busy?`動作中: ${LABELS[s.action]||s.action}`:'待機中';
 JN.forEach((n,i)=>{document.getElementById('t'+i).textContent=s.trims[n]});
 if(!gd.dataset.ok){gd.innerHTML=Object.keys(GK).map(k=>`<label>${GK[k]}<input name="${k}" type="number" value="${s.gait[k]}"></label>`).join('');gd.dataset.ok=1}
}).catch(()=>{st.textContent='接続できません'});
tick();setInterval(tick,1500);
const camSec=document.getElementById('camSec'),camImg=document.getElementById('camImg'),camMsg=document.getElementById('camMsg'),camPlay=document.getElementById('camPlay');
let camLive=true,camRot=0,camMir=false,camAvail=false,camEn=true;
const applyCamTf=()=>{const r=((camRot%360)+360)%360,sw=r===90||r===270;camImg.style.transform=`rotate(${r}deg)${camMir?' scaleX(-1)':''}${sw?' scale(0.75)':''}`};
const startCam=()=>{if(!camEn||!camAvail||!camLive||document.hidden)return;camMsg.hidden=false;camMsg.textContent='カメラに接続中…';camImg.src='/api/camera/stream?t='+Date.now()};
const stopCam=(txt)=>{camImg.removeAttribute('src');camImg.hidden=true;if(txt){camMsg.hidden=false;camMsg.textContent=txt}};
camImg.addEventListener('load',()=>{camImg.hidden=false;camMsg.hidden=true});
camImg.addEventListener('error',()=>{if(camLive&&camImg.getAttribute('src'))stopCam('カメラ映像を取得できません（USB 接続を確認してください）')});
camPlay.addEventListener('click',()=>{camLive=!camLive;camPlay.textContent=camLive?'一時停止':'再生';camLive?startCam():stopCam('一時停止中')});
document.getElementById('camRot').addEventListener('click',()=>{camRot=(camRot+90)%360;applyCamTf();post('/api/camera',{rotate:camRot})});
document.getElementById('camMir').addEventListener('click',()=>{camMir=!camMir;applyCamTf();post('/api/camera',{mirror:camMir})});
document.getElementById('camSnap').addEventListener('click',()=>{const a=document.createElement('a');a.href='/api/camera/snapshot?t='+Date.now();a.download=`flashduck-${Date.now()}.jpg`;a.click()});
document.addEventListener('visibilitychange',()=>document.hidden?stopCam(''):startCam());
const syncCam=()=>fetch('/api/camera').then(r=>r.json()).then(c=>{
 camEn=c.enabled;camAvail=c.available;camRot=c.rotate||0;camMir=!!c.mirror;applyCamTf();
 if(!camEn){camSec.hidden=true;stopCam('');return}
 camSec.hidden=false;
 if(!camAvail){stopCam(c.error||'カメラが見つかりません（AtomS3R-CAM の USB 接続を確認してください）');return}
 if(c.error&&camImg.hidden)camMsg.textContent=c.error;
 if(camLive&&!camImg.getAttribute('src')&&!document.hidden)startCam();
}).catch(()=>{});
syncCam();setInterval(syncCam,4000);
}
</script></body></html>"""


def build_page() -> bytes:
    page = (PAGE.replace("__LABELS__", json.dumps(LABELS, ensure_ascii=False))
            .replace("__ACTS__", json.dumps(ACTIONS)).replace("__JN__", json.dumps(JOINT_NAMES))
            .replace("__JJ__", json.dumps(JOINT_JA, ensure_ascii=False))
            .replace("__NEU__", json.dumps(NEUTRAL_POSE)))
    return page.encode("utf-8")


SETTINGS_PAGE = (Path(__file__).with_name("pages") / "settings.html")
TERMINAL_PAGE = (Path(__file__).with_name("pages") / "terminal.html")


def make_handler(ctrl: Controller, simulate: bool = False, camera: CameraStreamer | None = None):
    page = build_page()
    system = System(dry=simulate)
    cam = camera or CameraStreamer(ctrl.settings, simulate=simulate)
    term_argv = ["/bin/sh", "-c", "echo '(simulator) su -l '\"$1\"; exec ${SHELL:-/bin/sh} -i", "sh"] if simulate else None

    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"  # browsers reject a WebSocket upgrade answered as HTTP/1.0

        def log_message(self, *args):  # quiet
            pass

        def _send(self, code: int, body: bytes, ctype: str = "application/json") -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code: int = 200) -> None:
            self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"))

        def _sys(self, fn, *args):
            try:
                return self._json({"ok": True, "result": fn(*args)})
            except SystemError_ as e:
                return self._json({"ok": False, "error": str(e)}, 400)

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(200, page, "text/html; charset=utf-8")
            elif path == "/settings":
                self._send(200, SETTINGS_PAGE.read_bytes(), "text/html; charset=utf-8")
            elif path == "/terminal":
                self._send(200, TERMINAL_PAGE.read_bytes(), "text/html; charset=utf-8")
            elif path.startswith("/static/"):
                f = STATIC / path[len("/static/"):]
                if f.parent != STATIC or f.suffix not in STATIC_TYPES or not f.is_file():
                    return self._json({"error": "not found"}, 404)
                self._send(200, f.read_bytes(), STATIC_TYPES[f.suffix])
            elif path == "/api/status":
                self._json(ctrl.status())
            elif path == "/api/system/network":
                self._sys(lambda: {"status": system.network_status(), "saved": system.saved_networks()})
            elif path == "/api/system/scan":
                self._sys(system.scan)
            elif path == "/api/system/guard":
                self._sys(system.guard_status)
            elif path == "/api/sound":
                st = ctrl.settings
                self._json({"enabled": st.sound_enabled, "volume": st.sound_volume,
                            "speaker": simulate or speaker_present(),
                            "moods": [{"id": m, "label": MOOD_LABELS[m]} for m in MOODS]})
            elif path == "/api/sound/last.wav" and ctrl.voice and ctrl.voice.last_wav:
                self._send(200, ctrl.voice.last_wav, "audio/wav")
            elif path == "/api/camera":
                self._json(cam.status())
            elif path == "/api/camera/snapshot":
                snap = cam.snapshot()
                if not snap:
                    return self._json({"error": "no camera frame"}, 503)
                self._send(200, snap[0], snap[1])
            elif path == "/api/camera/stream":
                self._camera_stream()
            elif path == "/ws/terminal":
                self._terminal()
            else:
                self._json({"error": "not found"}, 404)

        def _camera_stream(self):
            if not ctrl.settings.camera_enabled:
                return self._json({"error": "camera disabled"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.end_headers()
            try:
                for frame, ctype in cam.stream_frames():
                    head = (f"--frame\r\nContent-Type: {ctype}\r\n"
                            f"Content-Length: {len(frame)}\r\n\r\n").encode("ascii")
                    self.wfile.write(head)
                    self.wfile.write(frame)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            self.close_connection = True

        def _terminal(self):
            from urllib.parse import parse_qs, urlsplit
            user = (parse_qs(urlsplit(self.path).query).get("user") or [""])[0]
            key = self.headers.get("Sec-WebSocket-Key")
            if self.headers.get("Upgrade", "").lower() != "websocket" or not key:
                return self._json({"error": "websocket only"}, 400)
            if not simulate and not login_user_ok(user):
                return self._json({"error": "unknown user"}, 403)
            self.send_response(101, "Switching Protocols")
            self.send_header("Upgrade", "websocket")
            self.send_header("Connection", "Upgrade")
            self.send_header("Sec-WebSocket-Accept", accept_key(key))
            self.end_headers()
            self.wfile.flush()
            self.close_connection = True
            serve_terminal(self.connection, user, term_argv + [user] if term_argv else None)

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                return self._json({"error": "bad json"}, 400)
            p = self.path
            if p == "/api/action":
                ok = ctrl.queue(str(body.get("name", "")), body.get("steps", 1),
                                body.get("speed", 1000), body.get("direction", 1),
                                body.get("amount", 0))
                return self._json({"ok": ok})
            if p == "/api/drive":
                ctrl.drive(int(body.get("mode", 0)), int(body.get("direction", 1)))
            elif p == "/api/stop":
                ctrl.stop()
            elif p == "/api/jog":
                ctrl.jog(int(body["joint"]), int(body["angle"]))
            elif p == "/api/trim":
                ctrl.set_trim(int(body["joint"]), int(body["value"]))
            elif p == "/api/neutral":
                ctrl.duck.move_servos(800, list(NEUTRAL_POSE))
            elif p == "/api/gait":
                cur = vars(ctrl.settings.gait)
                cur.update({k: int(v) for k, v in body.items() if k in Gait.__annotations__})
            elif p == "/api/save":
                ctrl.settings.save()
            elif p == "/api/sound":
                st = ctrl.settings
                if "enabled" in body:
                    st.sound_enabled = bool(body["enabled"])
                if "volume" in body:
                    st.sound_volume = int(clamp(int(body["volume"]), 0, 100))
                st.save()
            elif p == "/api/sound/play":
                if not (ctrl.voice and ctrl.voice.say(str(body.get("mood", "")), force=True)):
                    return self._json({"ok": False, "error": "鳴らせませんでした"}, 400)
            elif p == "/api/camera":
                st = ctrl.settings
                reopen = False
                if "enabled" in body:
                    st.camera_enabled = bool(body["enabled"])
                    reopen = True
                if "device" in body:
                    dev = str(body["device"]).strip() or "auto"
                    if dev != "auto" and not dev.startswith("/dev/video") and dev != "sim":
                        return self._json({"ok": False, "error": "不正なカメラ指定です"}, 400)
                    if dev != st.camera_device:
                        st.camera_device = dev
                        reopen = True
                if "width" in body and "height" in body:
                    w = int(clamp(int(body["width"]), 160, 1920))
                    h = int(clamp(int(body["height"]), 120, 1080))
                    if (w, h) != (st.camera_width, st.camera_height):
                        st.camera_width, st.camera_height = w, h
                        reopen = True
                if "fps" in body:
                    fps = int(clamp(int(body["fps"]), 1, 30))
                    if fps != st.camera_fps:
                        st.camera_fps = fps
                        reopen = True
                if "rotate" in body:
                    rot = int(body["rotate"]) % 360
                    if rot in (0, 90, 180, 270):
                        st.camera_rotate = rot
                if "mirror" in body:
                    st.camera_mirror = bool(body["mirror"])
                st.save()
                if reopen:
                    cam.restart()
                return self._json({"ok": True, "result": cam.status()})
            elif p == "/api/system/wifi/add":
                return self._sys(system.add_network, str(body.get("ssid", "")), str(body.get("psk", "")))
            elif p == "/api/system/wifi/delete":
                return self._sys(system.delete_network, str(body.get("uuid", "")))
            elif p == "/api/system/wifi/connect":
                return self._sys(system.connect_network, str(body.get("uuid", "")))
            elif p == "/api/system/guard/backup":
                return self._sys(system.guard_backup)
            elif p == "/api/system/power":
                what = str(body.get("what", ""))
                if what in ("poweroff", "reboot"):
                    ctrl.stop()
                    ctrl.duck.release()  # servos go limp instead of holding after shutdown
                return self._sys(system.power, what)
            else:
                return self._json({"error": "not found"}, 404)
            self._json({"ok": True})

    return Handler


def serve(ctrl: Controller, host: str = "0.0.0.0", port: int = 8080, simulate: bool = False) -> None:
    ThreadingHTTPServer((host, port), make_handler(ctrl, simulate=simulate)).serve_forever()
