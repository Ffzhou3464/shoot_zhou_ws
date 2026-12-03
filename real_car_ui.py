#!/usr/bin/env python3
"""Standard-library web console for the real-car Docker launcher."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import pty
import select
import threading
import time

ROOT = Path(__file__).resolve().parent
LOG_DIR = ROOT / "real_logs"
LOG_DIR.mkdir(exist_ok=True)
HTML = r'''<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>实车控制台</title>
<style>body{margin:0;background:#101820;color:#e8f0f2;font:15px sans-serif}header,section{padding:12px;margin:10px;background:#1b2a34;border-radius:8px}button{margin:4px;padding:9px;background:#167d9a;color:white;border:0;border-radius:5px;cursor:pointer}#status{display:flex;gap:14px;flex-wrap:wrap}.ok{color:#54d6a0}.bad{color:#ff7777}.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}canvas,img{width:100%;height:390px;background:#080d10;object-fit:contain}pre{height:230px;overflow:auto;background:#080d10;padding:8px;white-space:pre-wrap}.tabs button{background:#344854}@media(max-width:850px){.grid{grid-template-columns:1fr}}</style>
<header><h2>实车总控制台</h2><div id="status">读取状态…</div><button onclick="act('imu-cal')">IMU 60s 校准</button><button onclick="act('shoot')">射击测试</button><button onclick="act('fire')">发射一发</button><button onclick="act('slam')">开始建图</button><button onclick="act('save-stop')">保存地图并停止</button><button onclick="act('start')">一键跑全程</button><button onclick="act('run')">发送 1 起跑</button><button onclick="act('stop')">全部停止</button><span id="msg"></span></header>
<main class="grid"><section><h3>场地 / RViz 简图</h3><canvas id="map" width="720" height="520"></canvas></section><section><h3>实时相机</h3><img src="http://127.0.0.1:8766/stream/camera.mjpg"></section></main>
<section><h3>独立日志</h3><div class="tabs"><button onclick="logs('overview')">总览</button><button onclick="logs('hardware')">底盘/IMU</button><button onclick="logs('nav')">雷达/Nav2</button><button onclick="logs('vision')">视觉/相机</button><button onclick="logs('control')">主控/射击</button><button onclick="logs('bridge')">遥测桥</button></div><pre id="log"></pre></section>
<script>
let tab='overview';async function act(action){let r=await fetch('/api/action',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action})});let j=await r.json();document.querySelector('#msg').textContent=j.message||j.error||'完成'}
async function logs(t){tab=t;refreshLogs()}async function refreshLogs(){let r=await fetch('/api/logs?name='+tab);document.querySelector('#log').textContent=await r.text();let p=document.querySelector('#log');p.scrollTop=p.scrollHeight}
async function refresh(){try{let s=await (await fetch('/api/status')).json();document.querySelector('#status').innerHTML=Object.entries(s.devices).map(([k,v])=>`<span class="${v?'ok':'bad'}">${v?'●':'●'} ${k}</span>`).join('')+`<span>运行: ${s.running||'无'}</span>`;let t=await (await fetch('http://127.0.0.1:8766/api/telemetry')).json();draw(t)}catch(e){}refreshLogs()}function draw(t){let c=document.querySelector('#map'),x=c.getContext('2d');x.fillStyle='#101820';x.fillRect(0,0,c.width,c.height);if(!t.map)return;let m=t.map,w=m.info.width,h=m.info.height,res=m.info.resolution,o=m.info.origin.position,scale=Math.min((c.width-30)/(w*res),(c.height-30)/(h*res)),ox=(c.width-w*res*scale)/2,oy=(c.height-h*res*scale)/2;let im=x.createImageData(w,h);for(let i=0;i<m.data.length;i++){let v=m.data[i],g=v<0?85:255-Math.round(v*2.55);im.data.set([g,g,g,255],i*4)}let tmp=document.createElement('canvas');tmp.width=w;tmp.height=h;tmp.getContext('2d').putImageData(im,0,0);x.save();x.translate(ox,oy+h*res*scale);x.scale(scale*res,-scale*res);x.drawImage(tmp,0,0);const pt=p=>[ (p.x-o.x), (p.y-o.y) ];x.strokeStyle='#39d8e9';x.lineWidth=2/(scale*res);if(t.plan?.length){x.beginPath();t.plan.forEach((p,i)=>{let q=pt(p);i?x.lineTo(...q):x.moveTo(...q)});x.stroke()}x.fillStyle='#ff3b30';if(t.pose){let c=Math.cos(t.pose.yaw),s=Math.sin(t.pose.yaw);for(let p of t.scan||[]){let wx=t.pose.x+c*p[0]-s*p[1],wy=t.pose.y+s*p[0]+c*p[1];x.beginPath();x.arc(wx-o.x,wy-o.y,.018,0,7);x.fill()}}if(t.pose){let p=t.pose;x.translate(p.x-o.x,p.y-o.y);x.rotate(p.yaw);x.fillStyle='#20ba75';x.fillRect(-.15,-.175,.3,.35);x.beginPath();x.moveTo(.2,0);x.lineTo(.1,-.06);x.lineTo(.1,.06);x.fill()}x.restore()}
setInterval(refresh,700);refresh();
</script>'''


class Manager:
    def __init__(self):
        self.lock = threading.Lock()
        self.pid = None
        self.fd = None
        self.mode = ""

    def start(self, mode):
        with self.lock:
            if self.pid:
                return False, f"已有任务运行：{self.mode}"
            pid, fd = pty.fork()
            if pid == 0:
                os.chdir(ROOT)
                os.execv("./docker/run_real_car.sh", ["./docker/run_real_car.sh", mode])
            self.pid, self.fd, self.mode = pid, fd, mode
            threading.Thread(target=self._read, args=(pid, fd), daemon=True).start()
            return True, f"已启动 {mode}"

    def _read(self, pid, fd):
        path = LOG_DIR / "console.log"
        with path.open("ab") as out:
            while True:
                try:
                    ready, _, _ = select.select([fd], [], [], 0.5)
                    if ready:
                        data = os.read(fd, 4096)
                        if not data: break
                        out.write(data); out.flush()
                    done, _ = os.waitpid(pid, os.WNOHANG)
                    if done: break
                except (OSError, ChildProcessError): break
        with self.lock:
            if self.pid == pid:
                self.pid = self.fd = None; self.mode = ""

    def send(self, value):
        with self.lock:
            if not self.pid: return False
            os.write(self.fd, value)
            return True

    def stop(self):
        with self.lock:
            pid = self.pid
            if not pid: return False
            try: os.write(self.fd, b"\x03")
            except OSError: return False
            return True


manager = Manager()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_): pass

    def reply(self, obj, status=200):
        data = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(status); self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)

    def do_GET(self):
        if self.path == "/":
            data = HTML.encode(); self.send_response(200); self.send_header("Content-Type", "text/html; charset=utf-8"); self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)
        elif self.path == "/api/status":
            with manager.lock: running = manager.mode
            self.reply({"running": running, "devices": {"底盘串口": Path("/dev/abot").exists(), "射击串口": Path("/dev/shoot").exists(), "A1 雷达": Path("/dev/rplidar").exists(), "USB 相机": Path("/dev/video0").exists(), "IMU 已校准": (ROOT/"real_maps/imu_calibration.yaml").exists() or (Path.home()/".ros/imu_calibration.yaml").exists(), "场地地图": (ROOT/"real_maps/field_map.yaml").exists()}})
        elif self.path.startswith("/api/logs"):
            from urllib.parse import parse_qs, urlsplit
            name = parse_qs(urlsplit(self.path).query).get("name", ["overview"])[0]
            files = {"overview": "console.log", "hardware": "hardware.log", "nav": "nav.log", "vision": "vision.log", "control": "control.log", "bridge": "bridge.log"}
            path = LOG_DIR / files.get(name, "console.log")
            try: data = path.read_bytes()[-30000:]
            except FileNotFoundError: data = b""
            self.send_response(200); self.send_header("Content-Type", "text/plain; charset=utf-8"); self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data)
        else: self.send_error(404)

    def do_POST(self):
        try: action = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0")))).get("action", "")
        except (ValueError, json.JSONDecodeError): return self.reply({"error": "无效请求"}, 400)
        if action in ("imu-cal", "shoot", "slam", "start"):
            ok, msg = manager.start(action)
        elif action == "fire":
            ok = manager.send(b"\n"); msg = "已发送发射命令" if ok else "射击测试未运行"
        elif action == "run":
            ok = manager.send(b"1\n"); msg = "已发送起跑命令" if ok else "全程任务未运行"
        elif action == "save-stop":
            ok = manager.stop(); msg = "正在保存地图并停止" if ok else "当前无运行任务"
        elif action == "stop":
            ok = manager.stop(); msg = "正在停止全部进程" if ok else "当前无运行任务"
        else: return self.reply({"error": "未知操作"}, 400)
        self.reply({"ok": ok, "message": msg}, 200 if ok else 409)


def main():
    server = ThreadingHTTPServer(("127.0.0.1", 8765), Handler)
    print("实车控制台：http://127.0.0.1:8765", flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally:
        manager.stop(); server.server_close()


if __name__ == "__main__": main()
