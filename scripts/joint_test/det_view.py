#!/usr/bin/env python3
"""把 vision 的带框检测图像话题转成 MJPEG HTTP 流，供开发机浏览器实时查看。

用途：NX 上的 vision 只有在 `publish_det_img:=true` 时才发布
/soccer/debug/detection_img（JPEG）。本脚本在 **NX 本机**订阅该话题，
再用 HTTP（multipart/x-mixed-replace）转发给开发机。好处是不依赖跨机 DDS：
NX 的 CycloneDDS 白名单把域 100 绑在 10.1.2.4（有线口），WiFi 侧看不到 ROS 话题，
但 TCP 端口（默认 8080）在 WiFi 网段内是通的。

用法（NX 上，先 source 与 vision 相同的 ROS 环境）：
  python3 det_view.py                       # 0.0.0.0:8080，话题默认
  python3 det_view.py --port 8090
  python3 det_view.py --topic /soccer/debug/detection_img/robot0
启动后脚本会打印可用地址，开发机浏览器直接打开 http://<NX WiFi IP>:8080/

辅助端点：
  /           简易页面（自动刷新 MJPEG）
  /stream     MJPEG 流
  /healthz    最近一帧的序号/时间戳，用于判断链路是否活着

依赖：rclpy + sensor_msgs（无需 cv2 / cv_bridge，JPEG 字节直接转发）。
"""

import argparse
import signal
import socket
import subprocess
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!doctype html>
<html><head><meta charset="utf-8"><title>vision det debug</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px/1.4 monospace}
header{padding:6px 10px}#frame{max-width:100%;height:auto;display:block}
#stat{color:#8cf}</style></head>
<body><header>vision 带框检测图像 <span id="stat">(connecting…)</span></header>
<img id="frame" src="/stream">
<script>
const img=document.getElementById('frame'), stat=document.getElementById('stat');
let mode='stream';
// 有些浏览器/代理不渲染 multipart MJPEG（<img> 停在 0x0）：自动退回快照轮询，
// 任一浏览器都能看到画面，并在此处标出当前模式。
function useSnapshot(){ if(mode==='snapshot') return; mode='snapshot'; img.src='/snapshot.jpg?t='+Date.now(); }
img.onerror=useSnapshot;
setTimeout(()=>{ if(img.naturalWidth===0) useSnapshot(); },3000);
setInterval(()=>{ if(mode==='snapshot') img.src='/snapshot.jpg?t='+Date.now(); },250);
async function tick(){
  try{
    const r=await fetch('/healthz',{cache:'no-store'});const t=await r.text();
    const g=k=>((t.match(new RegExp('^'+k+'=(.*)$','m'))||[])[1]||'').trim();
    stat.textContent=`| ${mode==='stream'?'MJPEG':'快照回退'} | frames ${g('frames')} | 帧龄 ${g('age_ms')}ms | 发送耗时 ${g('write_ms')}ms`;
  }catch(e){stat.textContent='| 服务不可达';}
  setTimeout(tick,1000);
}
tick();
</script></body></html>
"""

# 低延迟关键：限制内核里“待发”的字节数。否则发送端 socket 缓冲会悄悄
# 吞下好几秒的画面，浏览器只能逐帧追，表现就是“画面越看越滞后”。
SNDBUF_BYTES = 128 * 1024
NOTSENT_LOWAT_BYTES = 32 * 1024


class FrameStore:
    """只保留最新一帧；HTTP 线程按序号等待新帧。"""

    def __init__(self) -> None:
        self._cond = threading.Condition()
        self._seq = 0
        self._jpeg = None
        self._stamp = 0.0
        self.updated_at = 0.0
        # 低延迟诊断：帧到达本地的墙上时间 + 最后一次发送的帧龄/阻塞耗时
        self._put_wall = 0.0
        self._last_send_age_ms = -1.0
        self._last_write_ms = -1.0

    def put(self, data: bytes, stamp: float) -> None:
        with self._cond:
            self._seq += 1
            self._jpeg = data
            self._stamp = stamp
            self._put_wall = time.time()
            self.updated_at = stamp
            self._cond.notify_all()

    def wait_newer(self, last_seq: int, timeout: float = 2.0):
        """阻塞到出现比 last_seq 新的帧；超时返回 (last_seq, None, 0)。"""
        with self._cond:
            if self._seq == last_seq:
                self._cond.wait(timeout)
            if self._seq == last_seq:
                return last_seq, None, 0.0
            return self._seq, self._jpeg, self._put_wall

    def note_send(self, age_ms: float, write_ms: float) -> None:
        """记录这次发送时帧已多旧、以及写 socket 被阻塞了多久。"""
        with self._cond:
            self._last_send_age_ms = age_ms
            self._last_write_ms = write_ms

    def snapshot(self):
        with self._cond:
            return (self._seq, self._jpeg, self._stamp, self._put_wall,
                    self._last_send_age_ms, self._last_write_ms)


class DetImageSub(Node):
    def __init__(self, topic: str, store: FrameStore) -> None:
        super().__init__("det_view")
        self.store = store
        qos = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(CompressedImage, topic, self.callback, qos)
        self.get_logger().info(f"subscribed {topic}")

    def callback(self, msg: CompressedImage) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.store.put(bytes(msg.data), stamp)


def make_handler(store: FrameStore, topic: str):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        # MJPEG 对延迟敏感：关 Nagle，避免小包互相等待
        disable_nagle_algorithm = True

        def setup(self):
            super().setup()
            # 低延迟：限制发送缓冲/未发字节，防止内核把好几帧排进队列。
            # 发送慢时 sendall 会阻塞，随后我们只取“最新帧”，延迟不再累积。
            try:
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, SNDBUF_BYTES)
                if hasattr(socket, "TCP_NOTSENT_LOWAT"):
                    self.connection.setsockopt(
                        socket.IPPROTO_TCP, socket.TCP_NOTSENT_LOWAT, NOTSENT_LOWAT_BYTES)
            except OSError:
                pass

        def log_message(self, fmt, *args):  # 每帧都刷日志没意义，静音
            pass

        def do_GET(self):  # noqa: N802
            if self.path in ("/", "/index.html"):
                body = PAGE.encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path.startswith("/stream"):
                self.stream()
            elif self.path.startswith("/snapshot"):
                # MJPEG 不可用时的回退：每次请求返回当前最新一帧（普通 <img> 就能显示）
                jpeg = store.snapshot()[1]
                if jpeg is None:
                    self.send_response(503)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(jpeg)))
                self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
                self.end_headers()
                self.wfile.write(jpeg)
            elif self.path == "/healthz":
                seq, jpeg, stamp, put_wall, send_age, write_ms = store.snapshot()
                age_ms = (time.time() - put_wall) * 1000.0 if put_wall else -1.0
                body = (
                    f"topic={topic}\nframes={seq}\nhas_frame={jpeg is not None}\n"
                    f"last_stamp={stamp:.6f}\nbytes={0 if jpeg is None else len(jpeg)}\n"
                    f"age_ms={age_ms:.0f}\n"
                    f"last_send_age_ms={send_age:.0f}\n"
                    f"write_ms={write_ms:.1f}\n"
                ).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/plain; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            else:
                self.send_response(404)
                self.send_header("Content-Length", "0")
                self.end_headers()

        def stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.end_headers()
            last_seq = 0
            try:
                while True:
                    # 只拿“当前最新帧”：发送慢时旧的帧直接被丢弃，延迟不会越看越大
                    seq, jpeg, put_wall = store.wait_newer(last_seq)
                    if jpeg is None:
                        continue          # 无新帧（或发布端还没开）
                    last_seq = seq
                    age_ms = (time.time() - put_wall) * 1000.0 if put_wall else -1.0
                    # 一帧合成一次 write：少 3 次系统调用，也不会被 Nagle 拆包等待
                    payload = (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n"
                               % len(jpeg) + jpeg + b"\r\n")
                    t0 = time.time()
                    self.wfile.write(payload)
                    store.note_send(age_ms, (time.time() - t0) * 1000.0)
            except (BrokenPipeError, ConnectionResetError):
                return                    # 浏览器关闭页面

    return Handler


def local_ipv4s():
    """列出本机 IPv4，用于打印访问地址（有线 10.1.2.x 排在后面）。"""
    ips = []
    try:
        out = subprocess.check_output(["hostname", "-I"], text=True, timeout=2)
        ips = [ip for ip in out.split() if "." in ip]
    except Exception:
        try:
            ips = [socket.gethostbyname(socket.gethostname())]
        except OSError:
            ips = []
    wifi = [ip for ip in ips if not ip.startswith("10.1.2.")]
    wired = [ip for ip in ips if ip.startswith("10.1.2.")]
    return wifi + wired


def main() -> int:
    parser = argparse.ArgumentParser(description="Serve the vision debug detection image as MJPEG")
    parser.add_argument("--topic", default="/soccer/debug/detection_img",
                        help="debug detection image topic (add /<robot_name> suffix if configured)")
    parser.add_argument("--bind", default="0.0.0.0", help="HTTP bind address")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port")
    args = parser.parse_args()

    store = FrameStore()
    rclpy.init()

    # rclpy 默认只把 SIGINT/SIGTERM 转成「关闭 context」，不会打断阻塞在
    # serve_forever() 的主线程；这里覆盖成抛 KeyboardInterrupt，保证 Ctrl+C 能退。
    def _interrupt(signum, frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, _interrupt)
    signal.signal(signal.SIGTERM, _interrupt)

    node = DetImageSub(args.topic, store)

    stop_evt = threading.Event()

    def spin() -> None:
        while not stop_evt.is_set() and rclpy.ok():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except Exception as exc:  # noqa: BLE001
                # 不要静默退出：订阅线程一死，表现就是画面停在某一帧不再更新。
                node.get_logger().error(f"spin_once failed: {exc!r}")
                break

    spin_thread = threading.Thread(target=spin, daemon=True)
    spin_thread.start()

    httpd = ThreadingHTTPServer((args.bind, args.port), make_handler(store, args.topic))
    httpd.daemon_threads = True

    print(f"[det_view] MJPEG ready: topic={args.topic} bind={args.bind}:{args.port}", flush=True)
    urls = [f"http://{ip}:{args.port}/" for ip in local_ipv4s()]
    if urls:
        print("[det_view] 开发机浏览器打开（WiFi 地址在前）：", flush=True)
        for url in urls:
            print(f"    {url}", flush=True)
    else:
        print(f"[det_view] 开发机浏览器打开 http://<NX-IP>:{args.port}/", flush=True)
    print("[det_view] Ctrl+C 退出", flush=True)

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_evt.set()
        httpd.server_close()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    print("\n[det_view] stopped")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
