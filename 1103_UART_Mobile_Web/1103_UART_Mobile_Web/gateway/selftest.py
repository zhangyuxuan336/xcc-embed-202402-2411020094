#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上位机逻辑自测(软件模拟, 非实板验收). 直接复用 gateway 的解析函数."""
import time
import datetime
import threading
import gateway

# 用假串口对象替换 SerialWorker 的读行为, 注入模拟帧
class FakeSerial:
    def __init__(self, lines):
        self.lines = list(lines)
        self.is_open = True
        self.written = []
    def read(self, n):
        if self.lines:
            data = self.lines.pop(0)
            return data
        time.sleep(0.01)
        return b""
    def write(self, data):
        self.written.append(data)
    def close(self):
        self.is_open = False

def test_parse():
    print("=== 测试1: ENV/ERR/TIME 解析 ===")
    w = gateway.SerialWorker("FAKE", 115200)
    fake = FakeSerial([
        b"ENV,26-12-01 16:00:00,26.3,45.0,OK\r\n",
        b"ERR,26-12-01 16:00:02,DHT11\r\n",
        b"TIME,OK,26-12-01 16:00:05\r\n",
    ])
    w.ser = fake

    # 手动跑解析(不启动完整线程循环), 逐帧喂入
    w.buf.extend(fake.read(64)); w._parse_lines()
    with gateway.LOCK:
        s = dict(gateway.STATE["last_sample"])
    print("ENV 样本:", s)
    assert s and abs(s["temp"] - 26.3) < 0.01 and abs(s["humi"] - 45.0) < 0.01

    w.buf.extend(fake.read(64)); w._parse_lines()
    with gateway.LOCK:
        err = gateway.STATE["sensor_error"]
    print("ERR 后 sensor_error:", err)
    assert err is True

    # 模拟已下发校时请求(pending)
    with gateway.LOCK:
        gateway.STATE["sync"]["pending"] = {"id": "1", "sent": "test"}
    w.buf.extend(fake.read(64)); w._parse_lines()
    with gateway.LOCK:
        result = gateway.STATE["sync"]["results"]
    print("校时结果:", result)
    assert any(v["result"] == "OK" for v in result.values())
    print("解析测试通过\n")

def test_snapshot():
    print("=== 测试2: 快照状态(断开/过期) ===")
    snap = gateway.build_snapshot()
    print("当前状态:", snap["status"], snap["status_text"])
    print("历史条数:", len(snap["history"]))
    assert "status" in snap and "sample" in snap and "history" in snap
    print("快照测试通过\n")

def test_sync_payload():
    print("=== 测试3: 校时下发 0xFF + 7字节 ===")
    w = gateway.SerialWorker("FAKE", 115200)
    fake = FakeSerial([])
    w.ser = fake
    dt = datetime.datetime(2026, 12, 1, 16, 30, 45)
    w._do_sync({"id": "1", "dt": dt})
    print("写入字节:", [list(x) for x in fake.written])
    assert fake.written[0] == b"\xFF"
    assert len(fake.written[1]) == 7
    assert list(fake.written[1]) == [26, 12, 1, 2, 16, 30, 45]  # 2026-12-1 是周二
    print("校时下发测试通过\n")

if __name__ == "__main__":
    test_parse()
    test_snapshot()
    test_sync_payload()
    print("全部自测通过 (软件模拟, 非实板验收)")
