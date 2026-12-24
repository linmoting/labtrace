#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
LabTrace OTA 固件下发脚本（面试演示用）。

把编译出的 bin 分帧，通过 MQTT 推到设备的 command 主题。
协议（JSON，与 Core/Src/app_ota.c 对应）：
  start: {"type":"ota","cmd":"start","size":N,"crc":C,"ver":V}
  data : {"type":"ota","cmd":"data","seq":I,"data":"<base64>"}   每片 96 字节
  end  : {"type":"ota","cmd":"end"}

可靠性（数据流期间设备只收不发，不执行任何 AT 命令）：
  设备按 seq*96 的固定偏移写 W25Q64，允许乱序/重复，用位图记录哪些帧已收到。
  脚本按 --gap 节拍连发全部 data 后发 end：
    - 设备收齐：回读整包算 CRC -> status 主题回 "ota_done" 或 "ota_err_*"；
    - 没收齐：回 "ota_need_<hex>"（位=1 表示该 seq 缺失），脚本只补发缺口帧，
      再发 end，直到收齐或重试次数用尽。
  无需窗口 ack，也不会出现 AT 发布与 MQTT 推送抢串口的问题。

  分窗确认（--window，默认 8 帧，0 = 退回纯连发）：
    2026-12-22 22:02 那轮实测：脚本按 6.7 帧/s 连发 450 帧，设备端 USART2 只进来
    约 120 帧的量（drop/ore 全 0），位图显示收到 0~91 和 422~449、中间 330 帧整段
    缺失，随后 ESP 的 MQTT 会话还断了。说明线上没有流控时，发得比 ESP/broker 消化
    得快就会中间成段丢。所以现在每发一窗就发一条 {"cmd":"check"}，设备回
    ota_ack_<已收帧数>（= 固件 otaRecvCount，唯一帧累计），脚本核对到齐再发下一窗；
    对不上就原窗重发（位图去重，重复帧无害）。end 之后的 ota_need 位图仍作最终兜底。

  !! 节拍上限：公共 broker 34.243.217.54 (broker.emqx.io) 对单发布客户端有
     ~10 条/秒 的限流，超出的 QoS1 消息直接被丢弃（本机 PC 端订阅实测：
     gap=0.05s 发 450 帧只到 191 帧，且呈"连续 10 帧一组"的丢法；
     gap=0.15s 发 450 帧到 449 帧）。所以 --gap/--retry-gap 默认 0.15s，
     不要为了快把它调小；偶尔漏的 1~2 帧由 ota_need 补发兜住。

依赖：pip install paho-mqtt
用法：
  python ota_send.py --bin ../MDK-ARM/stm32_001/stm32_001.bin --host 34.243.217.54
"""
import argparse
import base64
import json
import threading
import time
import zlib

import paho.mqtt.client as mqtt

TOPIC = "shengtu/program3/device/stm32_001/command"
STATUS_TOPIC = "shengtu/program3/device/stm32_001/status"   # 设备回执
QOS = 1
CHUNK = 96          # 每片原始字节数，与 app_ota.c 的 OTA_PKG_RAW_SIZE 一致
MAX_FW = 56 * 1024  # 新固件区上限，与 ota_common.h 的 OTA_FW_MAX_SIZE 一致
SETTLE = 0.5        # 收到 start 确认后等设备切回异步接收再发首帧
START_TIMEOUT = 20.0   # 等 start 擦除完成的确认（14 个扇区，最坏 6 s 左右）
RESULT_TIMEOUT = 10.0  # 等 end 后的回执（缺帧清单或 CRC 结果）
MAX_ROUNDS = 20        # 缺帧补发最大轮数
MAX_END_RETRY = 5      # end 无响应时重发次数


def build_frames(fw: bytes, version: int = 1):
    if len(fw) > MAX_FW:
        raise ValueError(f"firmware too big: {len(fw)} > {MAX_FW}")
    crc = zlib.crc32(fw) & 0xFFFFFFFF
    yield {"type": "ota", "cmd": "start", "size": len(fw), "crc": crc, "ver": version}
    seq = 0
    for off in range(0, len(fw), CHUNK):
        chunk = fw[off:off + CHUNK]
        yield {
            "type": "ota",
            "cmd": "data",
            "seq": seq,
            "data": base64.b64encode(chunk).decode("ascii"),
        }
        seq += 1
    yield {"type": "ota", "cmd": "end"}


def parse_need(text: str, data_count: int):
    """解析 ota_need_<hex>：返回缺失帧序号列表。"""
    hexstr = text[len("ota_need_"):]
    missing = []
    for byte_idx in range(0, len(hexstr) // 2):
        try:
            value = int(hexstr[byte_idx * 2:byte_idx * 2 + 2], 16)
        except ValueError:
            break
        for bit in range(8):
            if value & (1 << bit):
                seq = byte_idx * 8 + bit
                if seq < data_count:
                    missing.append(seq)
    return missing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", required=True, help="path to firmware .bin")
    ap.add_argument("--host", default="34.243.217.54", help="MQTT broker IP")
    ap.add_argument("--port", type=int, default=1883)
    ap.add_argument("--ver", type=int, default=1)
    ap.add_argument("--gap", type=float, default=0.15,
                    help="seconds between frames (public broker caps ~10 msg/s; keep >=0.12)")
    ap.add_argument("--retry-gap", type=float, default=0.15,
                    help="seconds between retransmitted frames")
    ap.add_argument("--start-timeout", type=float, default=START_TIMEOUT)
    ap.add_argument("--result-timeout", type=float, default=RESULT_TIMEOUT)
    ap.add_argument("--window", type=int, default=8,
                    help="frames per window before asking device to confirm (0 = stream all)")
    ap.add_argument("--win-timeout", type=float, default=4.0,
                    help="seconds to wait for one ota_ack_<n> after a check frame")
    ap.add_argument("--win-checks", type=int, default=6,
                    help="check attempts per window before resending that window")
    ap.add_argument("--win-resends", type=int, default=2,
                    help="max whole-window resends when confirmation does not arrive")
    args = ap.parse_args()

    with open(args.bin, "rb") as f:
        fw = f.read()
    frames = list(build_frames(fw, args.ver))
    data_count = len(frames) - 2
    print(f"firmware {len(fw)} bytes, CRC32=0x{zlib.crc32(fw) & 0xFFFFFFFF:08X}, "
          f"frames={len(frames)} ({data_count} data), "
          f"gap={args.gap}s, retry_gap={args.retry_gap}s", flush=True)

    try:
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)   # paho-mqtt 2.x
    except AttributeError:
        client = mqtt.Client()                                    # paho-mqtt 1.x

    ack_lock = threading.Lock()
    ack_event = threading.Event()
    ack_value = None
    result_lock = threading.Lock()
    result_event = threading.Event()
    result_text = None

    def on_connect(client, userdata, flags, reason_code, properties=None):
        rc = getattr(reason_code, 'value', reason_code)
        print(f"[MQTT] connected to {args.host}:{args.port}, rc={rc}", flush=True)
        if rc != 0:
            raise SystemExit(f"MQTT connect rejected, rc={rc}")

    def on_disconnect(client, userdata, flags, reason_code, properties=None):
        rc = getattr(reason_code, 'value', reason_code)
        print(f"[MQTT] disconnected, rc={rc}", flush=True)

    def on_message(client, userdata, msg):
        nonlocal ack_value, result_text
        text = msg.payload.decode("ascii", "ignore").strip()
        if text.startswith("ota_ack_"):
            try:
                value = int(text[len("ota_ack_"):])
            except ValueError:
                return
            print(f"[DEV] {text}", flush=True)
            with ack_lock:
                ack_value = value
            ack_event.set()
        elif text.startswith("ota_need_"):
            with result_lock:
                result_text = text
            result_event.set()
        elif text.startswith("ota_done") or text.startswith("ota_err_"):
            print(f"[DEV] {text}", flush=True)
            with result_lock:
                result_text = text
            result_event.set()

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    print(f"[MQTT] connecting to {args.host}:{args.port} ...", flush=True)
    try:
        client.connect(args.host, args.port, 60)
    except Exception as exc:
        raise SystemExit(f"MQTT connect FAILED: {exc}")
    client.loop_start()
    for _ in range(30):
        if client.is_connected():
            break
        time.sleep(0.1)
    if not client.is_connected():
        raise SystemExit("MQTT connect timeout (broker unreachable or wrong host/port)")
    client.subscribe(STATUS_TOPIC, qos=1)

    def publish(obj):
        client.publish(TOPIC, json.dumps(obj, separators=(",", ":")), qos=QOS)

    def send_data(seq, gap):
        publish(frames[seq + 1])
        time.sleep(gap)

    def wait_result(timeout):
        if not result_event.wait(timeout):
            return None
        with result_lock:
            text = result_text
        result_event.clear()
        return text

    # start 后设备要擦 W25Q64，擦完才回 ota_ack_0；在此之前发 data 必丢
    publish(frames[0])
    print("start sent, waiting device erase + ack ...", flush=True)
    if not ack_event.wait(args.start_timeout):
        raise SystemExit("no ack after start: device not receiving "
                         "(check --host matches device log, and [OTA] start OK)")
    ack_event.clear()
    print("[START] device erased, streaming data ...", flush=True)

    time.sleep(SETTLE)       # 等设备发完确认、切回异步接收，避免首帧被 AT 流程清掉

    def wait_ack(target, timeout):
        """等设备回 ota_ack_<n> 且 n >= target；返回看到的最大 n（一个都没收到则 None）。"""
        end = time.time() + timeout
        while True:
            with ack_lock:
                value = ack_value
            if value is not None and value >= target:
                return value
            left = end - time.time()
            if left <= 0:
                return value
            ack_event.wait(min(0.2, left))
            ack_event.clear()

    def send_window(start, stop):
        for seq in range(start, stop):
            send_data(seq, args.gap)

    if args.window <= 0:
        # 旧行为：一口气连发全部 data 帧（没有流控，公共 broker / ESP 消化不过来时会成段丢）
        for seq in range(data_count):
            send_data(seq, args.gap)
            if (seq + 1) % 50 == 0 or seq + 1 == data_count:
                print(f"[SEND] {seq + 1}/{data_count} frames sent", flush=True)
    else:
        start = 0
        while start < data_count:
            stop = min(start + args.window, data_count)
            target = stop          # 这一窗之前的所有帧都唯一收到时，设备 otaRecvCount 应等于 stop
            send_window(start, stop)
            resends = 0
            ok = False
            while not ok:
                got = None
                for attempt in range(args.win_checks):
                    ack_event.clear()
                    publish({"type": "ota", "cmd": "check"})
                    got = wait_ack(target, args.win_timeout)
                    if got is not None and got >= target:
                        ok = True
                        break
                    print(f"[WIN] {start}..{stop - 1}: device confirmed "
                          f"{got if got is not None else 0}/{target}, "
                          f"check {attempt + 1}/{args.win_checks}", flush=True)
                    time.sleep(0.3)
                if ok:
                    break
                resends += 1
                if resends > args.win_resends:
                    print(f"[WIN] WARN: device stuck at {got}/{target} for window "
                          f"{start}..{stop - 1}, moving on "
                          f"(final end + ota_need bitmap will repair it)", flush=True)
                    break
                print(f"[WIN] resend window {start}..{stop - 1} "
                      f"({resends}/{args.win_resends})", flush=True)
                send_window(start, stop)
            if ok:
                print(f"[WIN] {stop}/{data_count} confirmed", flush=True)
            start = stop

    publish(frames[-1])
    print("[END] sent, waiting device result ...", flush=True)

    end_retries = 0
    rounds = 0
    while True:
        result = wait_result(args.result_timeout)
        if result is None:
            end_retries += 1
            if end_retries > MAX_END_RETRY:
                raise SystemExit("[END] timeout: no response from device "
                                 "(device may still be receiving, check serial log)")
            print(f"[END] no response, resend end ({end_retries}/{MAX_END_RETRY})",
                  flush=True)
            publish(frames[-1])
            continue

        if result == "ota_done":
            print("done. device verified CRC and is rebooting into the new firmware.",
                  flush=True)
            break

        if result.startswith("ota_need_"):
            missing = parse_need(result, data_count)
            rounds += 1
            print(f"[NEED] round {rounds}: {len(missing)} missing frames, resending ...",
                  flush=True)
            if rounds > MAX_ROUNDS:
                raise SystemExit("too many retransmission rounds, abort")
            if missing:
                print(f"[NEED] first 20 missing: {missing[:20]}", flush=True)
                for seq in missing:
                    send_data(seq, args.retry_gap)
            publish(frames[-1])
            print("[END] resent, waiting device result ...", flush=True)
            continue

        if result.startswith("ota_err_"):
            raise SystemExit(f"OTA FAILED on device: {result}")

    client.loop_stop()
    client.disconnect()


if __name__ == "__main__":
    main()
