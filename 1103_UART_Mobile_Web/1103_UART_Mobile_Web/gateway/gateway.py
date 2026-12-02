#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32 DHT11 -> USART1 -> PC gateway -> HTTP -> 手机浏览器

业务协议(文本, 行以 \r\n 结束):
  上行 ENV: ENV,YY-MM-DD HH:MM:SS,T,H,OK     有效温湿度样本
  上行 ERR: ERR,YY-MM-DD HH:MM:SS,DHT11      传感器失败(保留旧值)
  上行 TIME: TIME,OK|FAIL,YY-MM-DD HH:MM:SS  校时确认结果
  上行 ACK: ACK,n | ACK,SYNC                  下行字节确认/重同步确认
  下行校时: 先发 0xFF 探测并恢复组包边界, 再发 7 字节 [年,月,日,周,时,分,秒]

用法:
  python gateway.py --port COMx --baud 115200 --http-port 8765
  python gateway.py --list  (仅列出可用串口)

HTTP API:
  GET  /            -> 网页
  GET  /api/data    -> 当前缓存(JSON)
  POST /api/sync    -> 请求校时, 立即返回 202 (仅表示已排队)
  GET  /api/sync/result?id=N -> 查询校时结果(设备 TIME 确认后返回 ok)
"""
import argparse
import json
import threading
import time
import datetime
import queue
from collections import deque

import serial
import serial.tools.list_ports
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

# ---------------- 全局状态 ----------------
LOCK = threading.Lock()
STATE = {
    "connected": False,      # 串口是否打开/近期有数据
    "port": "",
    "last_sample": None,     # 最新有效样本 dict
    "receive_time": None,    # 最近一次收到有效 ENV 的电脑本地时间(ISO)
    "sensor_error": False,   # 最近一次为 ERR
    "history": deque(maxlen=180),   # 最多 180 条, 重启不保留
    "good": 0,
    "bad": 0,
    "env_count": 0,
    "err_count": 0,
    "last_rx_monotonic": 0.0,       # 最近一次收到任意有效帧的单调时钟
    "sync": {"queued": 0, "results": {}, "pending": None},  # 校时状态
}

STALE_SECONDS = 7.0
SYNC_QUEUE = queue.Queue()
SYNC_RESULT_EVENT = threading.Event()


def now_iso():
    return datetime.datetime.now().isoformat(timespec="seconds")


def log(msg):
    print("[%s] %s" % (datetime.datetime.now().strftime("%H:%M:%S"), msg), flush=True)


# ---------------- 串口与协议解析 ----------------
class SerialWorker(threading.Thread):
    def __init__(self, port, baud, reconnect_interval=2.0):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.reconnect_interval = reconnect_interval
        self.running = True
        self.ser = None
        self.buf = bytearray()

    def open_port(self):
        try:
            s = serial.Serial(self.port, self.baud, timeout=0.2, write_timeout=1)
            self.ser = s
            with LOCK:
                STATE["port"] = self.port
            log("串口已打开: %s @ %d" % (self.port, self.baud))
            return True
        except Exception as e:
            log("打开串口失败 %s: %s" % (self.port, e))
            return False

    def run(self):
        while self.running:
            if self.ser is None or not self.ser.is_open:
                if not self.open_port():
                    with LOCK:
                        STATE["connected"] = False
                    time.sleep(self.reconnect_interval)
                    continue

            # 处理校时队列(逐条下发)
            try:
                req = SYNC_QUEUE.get_nowait()
                self._do_sync(req)
            except queue.Empty:
                pass

            try:
                data = self.ser.read(64)
            except Exception as e:
                log("串口读异常: %s" % e)
                self._close()
                continue

            if data:
                self.buf.extend(data)
                self._parse_lines()
                with LOCK:
                    STATE["last_rx_monotonic"] = time.monotonic()
            else:
                time.sleep(0.02)

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser = None
        with LOCK:
            STATE["connected"] = False
        log("串口断开, 尝试重连...")

    def _parse_lines(self):
        while b"\n" in self.buf:
            line, _, rest = bytes(self.buf).partition(b"\n")
            self.buf = bytearray(rest)
            line = line.strip().decode("ascii", errors="ignore")
            if line:
                self._handle_line(line)

    def _handle_line(self, line):
        parts = line.split(",")
        kind = parts[0]
        with LOCK:
            STATE["connected"] = True
            STATE["last_rx_monotonic"] = time.monotonic()

        if kind == "ENV" and len(parts) >= 5:
            # ENV,YY-MM-DD HH:MM:SS,T,H,OK
            ts_dev = parts[1]
            temp_s = parts[2]
            humi_s = parts[3]
            try:
                temp = float(temp_s)
                humi = float(humi_s)
            except ValueError:
                return
            sample = {
                "device_time": ts_dev,
                "temp": temp,
                "humi": humi,
                "status": "ok",
            }
            with LOCK:
                STATE["last_sample"] = sample
                STATE["receive_time"] = now_iso()
                STATE["sensor_error"] = False
                STATE["env_count"] += 1
                STATE["history"].append(dict(sample, recv=STATE["receive_time"]))
            log("ENV  T=%s H=%s" % (temp_s, humi_s))

        elif kind == "ERR":
            # 传感器失败: 保留旧值, 仅标记错误
            with LOCK:
                STATE["sensor_error"] = True
                STATE["err_count"] += 1
                STATE["receive_time"] = now_iso()
            log("ERR  保留上次读数并标错")

        elif kind == "TIME":
            # TIME,OK|FAIL,时间  -> 校时确认, 唤醒等待方
            result = parts[1] if len(parts) >= 2 else "FAIL"
            detail = parts[2] if len(parts) >= 3 else ""
            with LOCK:
                cur = STATE["sync"]["pending"]
                if cur is not None:
                    STATE["sync"]["results"][cur["id"]] = {
                        "result": result,
                        "detail": detail,
                        "time": now_iso(),
                    }
                    STATE["sync"]["pending"] = None
            SYNC_RESULT_EVENT.set()
            log("校时确认: %s %s" % (result, detail))

        elif kind == "ACK":
            # 文本 ACK, 仅日志
            pass

    def _do_sync(self, req):
        """先发 0xFF 恢复组包边界, 再发 7 字节日期时间"""
        if self.ser is None or not self.ser.is_open:
            with LOCK:
                STATE["sync"]["results"][req["id"]] = {
                    "result": "FAIL", "detail": "serial disconnected", "time": now_iso()
                }
                STATE["sync"]["pending"] = None
            SYNC_RESULT_EVENT.set()
            return
        dt = req["dt"]
        # 7 字节: [year2, month, day, week, hour, minute, second]
        week = dt.isoweekday()  # 周一=1 ... 周日=7
        payload = bytes([
            dt.year % 100, dt.month, dt.day, week,
            dt.hour, dt.minute, dt.second,
        ])
        try:
            self.ser.write(b"\xFF")
            time.sleep(0.05)
            self.ser.write(payload)
            with LOCK:
                STATE["sync"]["pending"] = {"id": req["id"], "sent": now_iso()}
            log("下发校时 0xFF + %s -> %s" % (list(payload), dt))
        except Exception as e:
            with LOCK:
                STATE["sync"]["results"][req["id"]] = {
                    "result": "FAIL", "detail": str(e), "time": now_iso()
                }
                STATE["sync"]["pending"] = None
            SYNC_RESULT_EVENT.set()
            log("下发校时失败: %s" % e)


# ---------------- 数据快照(供网页读取) ----------------
def build_snapshot():
    with LOCK:
        s = STATE
        sample = dict(s["last_sample"]) if s["last_sample"] else None
        recv = s["receive_time"]
        sensor_error = s["sensor_error"]
        connected = s["connected"]
        mono = s["last_rx_monotonic"]
        history = list(s["history"])
        info = {
            "port": s["port"],
            "good": s["good"],
            "bad": s["bad"],
            "env_count": s["env_count"],
            "err_count": s["err_count"],
            "pending_sync": s["sync"]["pending"],
        }

    stale = False
    if recv is not None:
        stale = (time.monotonic() - mono) > STALE_SECONDS

    # 状态判定: 断开 > 过期 > 异常 > 正常
    if not connected:
        status = "disconnected"
        status_text = "设备断开"
    elif stale:
        status = "stale"
        status_text = "数据过期(>7s)"
    elif sensor_error:
        status = "error"
        status_text = "传感器异常(保留旧值)"
    elif sample is not None:
        status = "ok"
        status_text = "正常"
    else:
        status = "waiting"
        status_text = "等待数据"

    return {
        "status": status,
        "status_text": status_text,
        "sample": sample,
        "receive_time": recv,
        "stale": stale,
        "connected": connected,
        "history": history,
        "server_time": now_iso(),
        "info": info,
    }


# ---------------- HTTP 服务 ----------------
INDEX_HTML = None  # 从 index.html 读取


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # 静默访问日志

    def _send(self, code, body, content_type):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        from urllib.parse import urlparse, parse_qs
        parsed = urlparse(self.path)
        path = parsed.path                 # 去掉 ?t=... 查询串, 避免精确匹配失败
        qs = parse_qs(parsed.query)

        if path in ("/", "/index.html"):
            body = INDEX_HTML.encode("utf-8")
            self._send(200, body, "text/html; charset=utf-8")

        elif path == "/api/data":
            body = json.dumps(build_snapshot(), ensure_ascii=False).encode("utf-8")
            self._send(200, body, "application/json; charset=utf-8")

        elif path == "/api/sync/result":
            # 查询最近一次校时结果: ?id=N
            idv = qs.get("id", [None])[0]
            with LOCK:
                results = STATE["sync"]["results"]
                if idv is not None and idv in results:
                    out = results[idv]
                elif results:
                    k = max(results.keys(), key=lambda x: int(x) if str(x).isdigit() else 0)
                    out = results[k]
                else:
                    out = None
            if out is None:
                body = json.dumps({"state": "pending"}, ensure_ascii=False).encode("utf-8")
            else:
                body = json.dumps({"state": "done", "result": out}, ensure_ascii=False).encode("utf-8")
            self._send(200, body, "application/json; charset=utf-8")

        else:
            self._send(404, b"Not Found", "text/plain")

    def do_POST(self):
        from urllib.parse import urlparse
        if urlparse(self.path).path == "/api/sync":
            # 只做排队, 用电脑本地时间; 立即返回 202 (仅表示已排队)
            dt = datetime.datetime.now()
            with LOCK:
                STATE["sync"]["queued"] += 1
                sid = str(STATE["sync"]["queued"])
            SYNC_QUEUE.put({"id": sid, "dt": dt})
            log("校时请求已排队 id=%s (HTTP 202 仅表示已排队)" % sid)
            body = json.dumps(
                {"accepted": True, "id": sid, "note": "queued, not confirmed"},
                ensure_ascii=False,
            ).encode("utf-8")
            self._send(202, body, "application/json; charset=utf-8")
        else:
            self._send(404, b"Not Found", "text/plain")


# ---------------- 主程序 ----------------
def list_ports():
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("未检测到串口")
    for p in ports:
        print("%s | %s" % (p.device, p.description))


def main():
    global INDEX_HTML
    ap = argparse.ArgumentParser(description="STM32 DHT11 Web Gateway")
    ap.add_argument("--port", default=None, help="串口名, 如 COM5; 不填则自动选择第一个非蓝牙串口")
    ap.add_argument("--baud", type=int, default=115200, help="波特率, 默认 115200")
    ap.add_argument("--http-port", type=int, default=8765, help="HTTP 端口, 默认 8765")
    ap.add_argument("--host", default="0.0.0.0", help="监听地址, 默认 0.0.0.0(手机可访问)")
    ap.add_argument("--list", action="store_true", help="仅列出串口后退出")
    args = ap.parse_args()

    if args.list:
        list_ports()
        return

    # 读取网页
    import os
    html_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "index.html")
    with open(html_path, "r", encoding="utf-8") as f:
        INDEX_HTML = f.read()

    # 选定串口
    port = args.port
    if not port:
        cands = [p for p in serial.tools.list_ports.comports()
                 if "蓝牙" not in p.description and "Bluetooth" not in p.description]
        if not cands:
            log("警告: 未找到非蓝牙串口, 将尝试 COM3; 可用 --list 查看")
            port = "COM3"
        else:
            port = cands[0].device
    log("目标串口: %s" % port)

    worker = SerialWorker(port, args.baud)
    worker.start()

    srv = ThreadingHTTPServer((args.host, args.http_port), Handler)
    log("HTTP 服务已启动: http://<本机IP>:%d  (本机 http://127.0.0.1:%d)" %
        (args.http_port, args.http_port))
    log("手机需与电脑在同一网络(热点), 访问 http://<电脑IP>:%d" % args.http_port)

    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        log("退出")
        worker.running = False
        srv.shutdown()


if __name__ == "__main__":
    main()
