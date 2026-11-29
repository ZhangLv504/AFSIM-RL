"""AFSIMRL M1.0 参考客户端（仅标准库）。

作用：作为控制通道的 Python 服务端，验证 wsf_rl_bridge.dll 的
      HELLO / OBS / ACT 闭环，并统计单步时延。

用法：
    1) 先启动本脚本（它会监听端口）
    2) 再运行 mission.exe（插件主动连接）

    python tools/m1_loop_probe.py --port 5599 --steps 30
        set WSF_PLUGIN_PATH=<...>\\cpp_plugin\\build\\Release\\plugin_stage
        set WSF_RL_PORT=5599
        <AFSIM>\\swdev\\src\\build\\Release\\mission.exe -es <scenario>
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import time
from typing import Dict, List, Optional


def recv_exact(conn: socket.socket, size: int) -> Optional[bytes]:
    buf = b""
    while len(buf) < size:
        chunk = conn.recv(size - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def recv_frame(conn: socket.socket) -> Optional[Dict]:
    header = recv_exact(conn, 4)
    if header is None:
        return None
    (length,) = struct.unpack(">I", header)
    payload = recv_exact(conn, length)
    if payload is None:
        return None
    text = payload.decode("utf-8", errors="replace")
    try:
        return json.loads(text)
    except json.JSONDecodeError:
        print(f"[m1] invalid JSON frame (len={length}): {text[:200]}")
        raise


def send_frame(conn: socket.socket, message: Dict) -> None:
    payload = json.dumps(message, separators=(",", ":")).encode("utf-8")
    conn.sendall(struct.pack(">I", len(payload)) + payload)


def percentile(values: List[float], ratio: float) -> float:
    if not values:
        return 0.0
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(round(ratio * (len(ordered) - 1)))))
    return ordered[index]


def choose_action(obs: List[float], mask: List[int], step_idx: int) -> List[int]:
    """基线策略：保持高度/速度，航向按目标相对方位轻微修正，雷达常开，能打就打。

    动作编码（与 spec 一致）：15 维 0/1 向量，每个分支恰好一个 1，
    分支切分 = [0..4] 航向 / [5..7] 高度 / [8..10] 速度 / [11..12] 雷达 / [13..14] 发射。
    """
    heading_idx = 2
    if len(obs) > 16 and obs[14] > 0.5:  # 有航迹时按 ATA 决策
        if obs[16] > 0.1:
            heading_idx = 4
        elif obs[16] < -0.1:
            heading_idx = 0

    fire_idx = 1 if (mask[14] == 1 and step_idx % 5 == 4) else 0

    action = [0] * 15
    action[heading_idx] = 1
    action[5 + 1] = 1   # 高度保持
    action[8 + 1] = 1   # 速度保持
    action[11 + 1] = 1  # 雷达开
    action[13 + fire_idx] = 1

    # 掩码不允许的档位一律清零
    return [flag if allowed else 0 for flag, allowed in zip(action, mask)]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=5599)
    parser.add_argument("--steps", type=int, default=30, help="最多交互步数")
    args = parser.parse_args()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.host, args.port))
    server.listen(1)
    print(f"[m1] listening on {args.host}:{args.port} ...", flush=True)

    conn, addr = server.accept()
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print(f"[m1] plugin connected from {addr}", flush=True)

    hello = recv_frame(conn)
    if hello is None:
        print("[m1] handshake failed: no HELLO")
        return 2
    print(f"[m1] HELLO: {json.dumps(hello, ensure_ascii=False)}", flush=True)
    send_frame(conn, {"type": "HELLO_ACK", "ok": True})

    loop_times: List[float] = []
    last_obs_time = time.perf_counter()
    step_count = 0

    try:
        while True:
            obs = recv_frame(conn)
            if obs is None:
                print("[m1] connection closed by plugin")
                break

            now = time.perf_counter()
            loop_times.append((now - last_obs_time) * 1000.0)
            last_obs_time = now

            step_idx = int(obs.get("step_idx", 0))
            mask = obs.get("action_mask", [1] * 15)
            obs_vec = obs.get("obs", [])
            step_count += 1

            if step_count in (2, 6) and len(obs_vec) >= 36:
                # M1.1 关键字段抽查：燃油/弹药/雷达/冷却/在飞/告警 + 航迹/威胁
                print(
                    "[m1] obs-check "
                    f"fuel={obs_vec[8]:.3f} ammo={obs_vec[9]:.3f} radar={obs_vec[10]:.0f} "
                    f"cool={obs_vec[11]:.0f} inflight={obs_vec[12]:.3f} warn={obs_vec[13]:.0f} "
                    f"aa=({obs_vec[18]:.3f},{obs_vec[19]:.3f}) dalt={obs_vec[20]:.3f} "
                    f"closure={obs_vec[21]:.3f} age={obs_vec[23]:.3f} "
                    f"threat1={obs_vec[24]:.0f}/{obs_vec[25]:.3f} threat2={obs_vec[29]:.0f}",
                    flush=True,
                )

            if step_count <= 3 or obs.get("done"):
                print(
                    f"[m1] step={step_idx} t={obs.get('sim_time')} done={obs.get('done')} "
                    f"obs[:6]={[round(v, 3) for v in obs_vec[:6]]} "
                    f"track_has={obs_vec[14] if len(obs_vec) > 14 else None} "
                    f"range_norm={round(obs_vec[15], 3) if len(obs_vec) > 15 else None}",
                    flush=True,
                )

            if obs.get("done") or step_count >= args.steps:
                send_frame(conn, {"type": "ACT", "step_idx": step_idx, "cmd": "TERMINATE"})
                print("[m1] sent TERMINATE")
                break

            action = choose_action(obs_vec, mask, step_idx)
            send_frame(conn, {"type": "ACT", "step_idx": step_idx, "cmd": "STEP", "action": action})
    finally:
        try:
            conn.close()
        finally:
            server.close()

    if loop_times:
        # 第一个间隔包含握手后的等待，剔除
        samples = loop_times[1:] or loop_times
        print(
            "[m1] step interval ms: "
            f"P50={percentile(samples, 0.50):.2f} "
            f"P95={percentile(samples, 0.95):.2f} "
            f"P99={percentile(samples, 0.99):.2f} "
            f"max={max(samples):.2f} n={len(samples)}"
        )
    print(f"[m1] total steps = {step_count}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
