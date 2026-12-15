"""Phone-friendly web console (standard library only).

Open http://<pi-address>:8080 on a phone on the same Wi-Fi.
"""

from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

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
</style></head><body>
<h1>Flashduck</h1><nav class="nav"><a href="/settings">設定</a><a href="/terminal">ターミナル</a></nav><div id="st">接続中…</div>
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


def serve(ctrl: Controller, host: str = "0.0.0.0", port: int = 8080, simulate: bool = False) -> None:
    page = build_page()
    system = System(dry=simulate)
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
            elif path == "/ws/terminal":
                self._terminal()
            else:
                self._json({"error": "not found"}, 404)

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

    ThreadingHTTPServer((host, port), Handler).serve_forever()
