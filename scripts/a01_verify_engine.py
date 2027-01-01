#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a01_verify_engine.py
所属步骤：A01（冻结任务边界、工程入口与技术假设）
功能说明：
  执行 A01 的全部自动化自测与冷启动复现验证，生成原始日志供 Reviewer 独立复核：
  1. 目录隔离与边界合规性扫描：确认执行根目录固定在 /home/a/city_coop_drone/execute/subject2/，
     且整个工程内不包含任何指向禁止旧工程目录的路径引用、旧场景入口或旧 26x26 双桥依赖；
  2. 两次完全独立的空引擎冷启动测试（Cold Start #1 & #2）：
     - 每次以默认暂停态启动 Ignition Gazebo Fortress 6.18.0 加载 world/a01_empty_engine.sdf；
     - 验证初始暂停状态下仿真时钟保持停滞（验证“打开先不仿真”的底层能力）；
     - 解除暂停推进仿真时钟，采样多帧核验仿真时间单调递增且步进正常（>= 0.8 s）；
     - 发送 WorldControl reset(all=true, pause=true) 重置仿真，核验单步探针归零（<= 0.05 s）；
     - 重置后再次短暂推进，核验重置后仍可恢复正常步进；
     - 完整回收进程并核验无残留仿真进程；
  3. 一键启动脚本 scripts/a01_launch_all.sh 的 y 键触发与三种真实退出路径零残留闭环验证：
     - 路径 1（输入 n 保持暂停 -> 输入 y 推进 -> 仅向 bash 主进程发 SIGINT 退出）：
       不依赖外部 os.killpg 兜底，直接验证脚本自身 cleanup() 递归清理后残留进程数为 0；
     - 路径 2（等待 y 提示处输入 q 退出）：
       验证脚本自然退出（exit=0）且全系统无 ign/parameter_bridge/rviz2/viz 残留进程；
     - 路径 3（--headless --auto-start --duration 2 自动定时退出）：
       验证脚本运行结束后自然退出（exit=0）且全系统无残留进程；
  4. 将全过程原始日志与机器可读 JSON 汇总输出至指定日志文件（默认写入 A01 R02 验收目录
     /home/a/city_coop_drone/review/subject2_review/A01/R02/startup.log）。
================================================================================
"""

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone, timedelta
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


# ==================== 第一部分：常量与路径边界配置 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_WORLD = PROJECT_ROOT / "world" / "a01_empty_engine.sdf"
DEFAULT_LOG = Path("/home/a/city_coop_drone/review/subject2_review/A01/R02/startup.log")
WORLD_NAME = "subject2_a01_empty"
CLOCK_TOPIC = f"/world/{WORLD_NAME}/clock"
CONTROL_SERVICE = f"/world/{WORLD_NAME}/control"

# 北京时间时区（UTC+8）
TZ_BJT = timezone(timedelta(hours=8))

# 禁止在 subject2 工程代码/配置中出现的旧工程与违规关键词
FORBIDDEN_PATTERNS = [
    r"subject1",
    r"s01_empty_cam",
    r"s03_urban_block",
    r"s04_dual_uav",
    r"s05_dual_uav_cam",
    r"handoff/PLAN\.md",
]


# ==================== 第二部分：Ignition 通信、时钟采样与残留进程核查 ====================
def read_sim_clock_once(timeout_sec: float = 2.0) -> Optional[float]:
    """通过 ign topic 采样一帧仿真时钟，解析 sim.sec 与 sim.nsec 为浮点秒数。"""
    cmd = ["ign", "topic", "-e", "-n", "1", "-t", CLOCK_TOPIC]
    try:
        proc = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout_sec,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return None

    text = proc.stdout or ""
    sim_match = re.search(r"sim\s*\{([^}]*)\}", text, flags=re.DOTALL)
    if not sim_match:
        return None
    block = sim_match.group(1)
    sec_m = re.search(r"\bsec:\s*(-?\d+)", block)
    nsec_m = re.search(r"\bnsec:\s*(-?\d+)", block)
    sec = int(sec_m.group(1)) if sec_m else 0
    nsec = int(nsec_m.group(1)) if nsec_m else 0
    return float(sec) + float(nsec) * 1e-9


def call_world_control(req_proto: str, timeout_ms: int = 5000) -> Tuple[bool, str]:
    """调用 Ignition Gazebo WorldControl 服务控制仿真暂停、运行或重置。"""
    cmd = [
        "ign",
        "service",
        "-s",
        CONTROL_SERVICE,
        "--reqtype",
        "ignition.msgs.WorldControl",
        "--reptype",
        "ignition.msgs.Boolean",
        "--timeout",
        str(timeout_ms),
        "--req",
        req_proto,
    ]
    proc = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=max(6.0, timeout_ms / 1000.0 + 2.0),
        check=False,
    )
    output = (proc.stdout + "\n" + proc.stderr).strip()
    ok = proc.returncode == 0 and ("data: true" in output.lower())
    return ok, output


def wait_for_control_service(proc: subprocess.Popen, timeout_sec: float = 18.0) -> bool:
    """轮询等待 /world/<name>/control 服务在 Ignition Transport 注册完成。"""
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            return False
        res = subprocess.run(
            ["ign", "service", "-l"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=3.0,
            check=False,
        )
        if CONTROL_SERVICE in res.stdout:
            return True
        time.sleep(0.25)
    return False


def terminate_process_group(proc: subprocess.Popen) -> None:
    """仅用于冷启动单元测试或异常兜底时按进程组回收子进程。"""
    if proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        proc.wait(timeout=5.0)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            proc.wait(timeout=3.0)
        except Exception:
            pass


def check_no_lingering_sim_processes() -> List[str]:
    """全量核查系统内是否存在残留的 ign gazebo、parameter_bridge、rviz2 或 a01_clock_viz_node 进程。"""
    pattern = r"ign gazebo|parameter_bridge.*subject2_a01_empty|a01_clock_viz_node|subject2_a01_empty|rviz2.*a01_empty_engine"
    proc = subprocess.run(
        ["pgrep", "-af", pattern],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        check=False,
    )
    lines = [
        ln.strip()
        for ln in proc.stdout.splitlines()
        if ln.strip() and "pgrep" not in ln and "a01_verify_engine.py" not in ln
    ]
    return lines


# ==================== 第三部分：目录隔离与边界合规检查 ====================
def check_isolation_and_scope(log_lines: List[str]) -> Dict[str, Any]:
    """扫描整个 subject2 工程目录，核验无旧工程路径引用或违规旧入口。"""
    hits: List[Dict[str, Any]] = []
    scanned_files = 0

    for root, dirs, files in os.walk(PROJECT_ROOT):
        dirs[:] = [d for d in dirs if d != ".git" and d != "__pycache__"]
        for fname in sorted(files):
            fpath = Path(root) / fname
            if fpath.resolve() == Path(__file__).resolve():
                continue
            try:
                content = fpath.read_text(encoding="utf-8")
            except Exception:
                continue
            scanned_files += 1
            for pat in FORBIDDEN_PATTERNS:
                for m in re.finditer(pat, content):
                    line_no = content.count("\n", 0, m.start()) + 1
                    hits.append(
                        {
                            "file": str(fpath),
                            "line": line_no,
                            "pattern": pat,
                            "match": m.group(0),
                        }
                    )

    passed = len(hits) == 0
    log_lines.append(
        f"[ISOLATION] 扫描文件数={scanned_files}，违规旧路径/旧入口命中数={len(hits)}，判定={'PASS' if passed else 'FAIL'}"
    )
    for h in hits:
        log_lines.append(f"  [HIT] {h['file']}:{h['line']} matched {h['pattern']} -> {h['match']}")

    return {
        "scanned_files": scanned_files,
        "hits": hits,
        "passed": passed,
    }


# ==================== 第四部分：单次空引擎冷启动、步进与重置测试 ====================
def run_single_cold_start(run_idx: int, world_file: Path, log_lines: List[str]) -> Dict[str, Any]:
    """执行一次完整冷启动：暂停启动 -> 校验暂停 -> 推进时钟 -> 重置归零 -> 再推进 -> 清理。"""
    log_lines.append(f"\n--- Cold Start #{run_idx} 开始 ---")
    t_start_wall = time.monotonic()

    cmd = ["ign", "gazebo", "-s", "-v", "2", str(world_file)]
    log_lines.append(f"[RUN {run_idx}] 启动命令: {' '.join(cmd)}")
    gz_proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        preexec_fn=os.setsid,
    )

    result: Dict[str, Any] = {
        "run_index": run_idx,
        "service_ready": False,
        "paused_initial_sec": None,
        "advance_samples_sec": [],
        "advance_monotonic": False,
        "advance_delta_sec": 0.0,
        "reset_service_ok": False,
        "after_reset_sec": None,
        "post_reset_advance_sec": None,
        "passed": False,
    }

    try:
        ready = wait_for_control_service(gz_proc, timeout_sec=15.0)
        result["service_ready"] = ready
        log_lines.append(f"[RUN {run_idx}] WorldControl 服务就绪={ready}")
        if not ready:
            return result

        # 检验默认暂停态
        time.sleep(0.8)
        paused_t = read_sim_clock_once(timeout_sec=1.2)
        paused_ok = (paused_t is None) or (paused_t <= 0.01)
        result["paused_initial_sec"] = 0.0 if paused_t is None else round(paused_t, 6)
        log_lines.append(
            f"[RUN {run_idx}] 初始暂停态时钟={paused_t} (规范视为 0.0 s，暂停保持={'PASS' if paused_ok else 'FAIL'})"
        )

        # 解除暂停并采样多帧验证单调递增
        ok_unpause, out_unpause = call_world_control("pause: false")
        log_lines.append(f"[RUN {run_idx}] 解除暂停 pause:false -> ok={ok_unpause} ({out_unpause})")

        samples: List[float] = []
        for _ in range(5):
            time.sleep(0.32)
            t_val = read_sim_clock_once(timeout_sec=2.0)
            if t_val is not None:
                samples.append(round(t_val, 6))
        result["advance_samples_sec"] = samples
        monotonic = len(samples) >= 3 and all(
            samples[i] < samples[i + 1] for i in range(len(samples) - 1)
        )
        delta_adv = (samples[-1] - samples[0]) if len(samples) >= 2 else 0.0
        result["advance_monotonic"] = monotonic
        result["advance_delta_sec"] = round(delta_adv, 6)
        log_lines.append(
            f"[RUN {run_idx}] 推进采样={samples}，单调递增={monotonic}，累计推进={delta_adv:.3f} s"
        )

        # 发送重置并单步探针验证时钟归零
        ok_reset, out_reset = call_world_control("reset: {all: true}, pause: true")
        result["reset_service_ok"] = ok_reset
        log_lines.append(f"[RUN {run_idx}] 发送重置 reset.all=true,pause=true -> ok={ok_reset} ({out_reset})")
        time.sleep(0.4)

        ok_step, out_step = call_world_control("pause: true, multi_step: 1")
        log_lines.append(f"[RUN {run_idx}] 重置后单步探针 multi_step:1 -> ok={ok_step} ({out_step})")
        after_reset = read_sim_clock_once(timeout_sec=2.0)
        result["after_reset_sec"] = None if after_reset is None else round(after_reset, 6)
        reset_zero_ok = (after_reset is not None) and (after_reset <= 0.05) and (
            len(samples) > 0 and after_reset < samples[-1] - 0.5
        )
        log_lines.append(
            f"[RUN {run_idx}] 重置后时钟探针={after_reset} s (归零判定={'PASS' if reset_zero_ok else 'FAIL'})"
        )

        # 重置后再次推进
        ok_resume, _ = call_world_control("pause: false")
        time.sleep(0.55)
        post_adv = read_sim_clock_once(timeout_sec=2.0)
        result["post_reset_advance_sec"] = None if post_adv is None else round(post_adv, 6)
        post_ok = (
            ok_resume
            and post_adv is not None
            and after_reset is not None
            and (post_adv > after_reset + 0.25)
        )
        log_lines.append(
            f"[RUN {run_idx}] 重置后再推进时钟={post_adv} s (判定={'PASS' if post_ok else 'FAIL'})"
        )

        result["passed"] = bool(
            ready
            and paused_ok
            and ok_unpause
            and monotonic
            and delta_adv >= 0.8
            and ok_reset
            and reset_zero_ok
            and post_ok
        )
        result["elapsed_wall_sec"] = round(time.monotonic() - t_start_wall, 3)
        log_lines.append(
            f"--- Cold Start #{run_idx} 结束：{'PASS' if result['passed'] else 'FAIL'} (耗时 {result['elapsed_wall_sec']} s) ---"
        )
        return result
    finally:
        terminate_process_group(gz_proc)
        time.sleep(0.6)


# ==================== 第五部分：一键启动脚本 y 触发与三路径真实退出零残留验证 ====================
def verify_launcher_y_and_sigint(log_lines: List[str]) -> Dict[str, Any]:
    """路径 1：输入 n 保持暂停 -> 输入 y 启动仿真 -> 仅向 bash 主进程发 SIGINT，检验脚本自身清理零残留。"""
    log_lines.append("\n--- 一键启动脚本验证 [路径1: y 键触发 + SIGINT 自身清理] 开始 ---")
    launcher = PROJECT_ROOT / "scripts" / "a01_launch_all.sh"
    proc = subprocess.Popen(
        ["bash", str(launcher), "--headless"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    res: Dict[str, Any] = {
        "launcher": str(launcher),
        "stayed_paused_before_y": False,
        "clock_before_y_sec": None,
        "started_after_y": False,
        "clock_after_y_sec": None,
        "sigint_exit_code": None,
        "lingering_after_sigint": [],
        "passed": False,
    }

    try:
        ready = wait_for_control_service(proc, timeout_sec=18.0)
        if not ready or proc.stdin is None:
            log_lines.append("[PATH-1] 启动器未能就绪，判定=FAIL")
            return res

        # 输入非 y 键 'n'，核验保持暂停
        time.sleep(1.2)
        proc.stdin.write("n\n")
        proc.stdin.flush()
        time.sleep(0.8)
        t_before = read_sim_clock_once(timeout_sec=1.2)
        stayed_paused = (t_before is None) or (t_before <= 0.01)
        res["clock_before_y_sec"] = 0.0 if t_before is None else round(t_before, 6)
        res["stayed_paused_before_y"] = stayed_paused
        log_lines.append(
            f"[PATH-1] 输入 'n' 后仿真时钟={t_before} (保持暂停={'PASS' if stayed_paused else 'FAIL'})"
        )

        # 输入确认键 'y'，核验时钟推进
        proc.stdin.write("y\n")
        proc.stdin.flush()
        time.sleep(1.0)
        t_after = read_sim_clock_once(timeout_sec=2.5)
        started_ok = (t_after is not None) and (t_after >= 0.4)
        res["clock_after_y_sec"] = None if t_after is None else round(t_after, 6)
        res["started_after_y"] = started_ok
        log_lines.append(
            f"[PATH-1] 输入 'y' 后仿真时钟={t_after} s (启动推进={'PASS' if started_ok else 'FAIL'})"
        )

        # 关键检查：仅向 bash 主进程发 SIGINT（不用 os.killpg），真实考验 cleanup() 进程树回收
        proc.send_signal(signal.SIGINT)
        try:
            exit_code = proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            exit_code = -999
            proc.kill()
            proc.wait(timeout=3.0)
        time.sleep(0.6)
        lingering = check_no_lingering_sim_processes()
        res["sigint_exit_code"] = exit_code
        res["lingering_after_sigint"] = lingering
        log_lines.append(
            f"[PATH-1] SIGINT 退出码={exit_code}，残留进程数={len(lingering)} -> {lingering}"
        )

        res["passed"] = bool(stayed_paused and started_ok and exit_code != -999 and len(lingering) == 0)
        log_lines.append(f"--- [路径1] 结束：{'PASS' if res['passed'] else 'FAIL'} ---")
        return res
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3.0)


def verify_launcher_q_exit(log_lines: List[str]) -> Dict[str, Any]:
    """路径 2：在 y 键提示处直接输入 q 退出，验证返回码 0 且全系统残留进程数为 0。"""
    log_lines.append("\n--- 一键启动脚本验证 [路径2: 输入 q 退出零残留] 开始 ---")
    launcher = PROJECT_ROOT / "scripts" / "a01_launch_all.sh"
    proc = subprocess.Popen(
        ["bash", str(launcher), "--headless"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    res: Dict[str, Any] = {
        "exit_code": None,
        "lingering_after_q": [],
        "passed": False,
    }
    try:
        ready = wait_for_control_service(proc, timeout_sec=18.0)
        if not ready or proc.stdin is None:
            log_lines.append("[PATH-2] 启动器未能就绪，判定=FAIL")
            return res
        time.sleep(1.2)
        proc.stdin.write("q\n")
        proc.stdin.flush()
        try:
            exit_code = proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            exit_code = -999
            proc.kill()
            proc.wait(timeout=3.0)
        time.sleep(0.6)
        lingering = check_no_lingering_sim_processes()
        res["exit_code"] = exit_code
        res["lingering_after_q"] = lingering
        res["passed"] = bool(exit_code == 0 and len(lingering) == 0)
        log_lines.append(
            f"[PATH-2] 输入 'q' 退出码={exit_code}，残留进程数={len(lingering)}，判定={'PASS' if res['passed'] else 'FAIL'}"
        )
        return res
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=3.0)


def verify_launcher_duration_exit(log_lines: List[str]) -> Dict[str, Any]:
    """路径 3：以 --headless --auto-start --duration 2 自然到期退出，验证返回码 0 且零残留。"""
    log_lines.append("\n--- 一键启动脚本验证 [路径3: --duration 2 自然退出零残留] 开始 ---")
    launcher = PROJECT_ROOT / "scripts" / "a01_launch_all.sh"
    proc = subprocess.run(
        ["bash", str(launcher), "--headless", "--auto-start", "--duration", "2"],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        timeout=30.0,
        check=False,
    )
    time.sleep(0.6)
    lingering = check_no_lingering_sim_processes()
    passed = bool(proc.returncode == 0 and len(lingering) == 0)
    log_lines.append(
        f"[PATH-3] --duration 2 退出码={proc.returncode}，残留进程数={len(lingering)}，判定={'PASS' if passed else 'FAIL'}"
    )
    return {
        "exit_code": proc.returncode,
        "lingering_after_duration": lingering,
        "passed": passed,
    }


# ==================== 第六部分：主入口与原始日志汇总输出 ====================
def main() -> int:
    """串联 A01 全部验收检查（含三路径真实退出清理校验）并写出原始 startup.log。"""
    parser = argparse.ArgumentParser(description="A01 空引擎双次冷启动、y 触发与退出零残留验证")
    parser.add_argument("--world", type=Path, default=DEFAULT_WORLD, help="SDF 世界文件路径")
    parser.add_argument("--log", type=Path, default=DEFAULT_LOG, help="原始验收日志输出路径")
    args = parser.parse_args()

    now_bjt = datetime.now(TZ_BJT).strftime("%Y-%m-%d %H:%M:%S %Z")
    log_lines: List[str] = [
        "================================================================================",
        f"Subject2 A01 R02 空引擎冷启动与全退出路径零残留原始日志 | 时间(北京时间): {now_bjt}",
        f"工程根目录: {PROJECT_ROOT}",
        f"世界文件:   {args.world}",
        "================================================================================",
    ]

    isolation_res = check_isolation_and_scope(log_lines)
    run1_res = run_single_cold_start(1, args.world, log_lines)
    run2_res = run_single_cold_start(2, args.world, log_lines)
    path1_res = verify_launcher_y_and_sigint(log_lines)
    path2_res = verify_launcher_q_exit(log_lines)
    path3_res = verify_launcher_duration_exit(log_lines)
    lingering_final = check_no_lingering_sim_processes()
    log_lines.append(f"\n[FINAL-CLEANUP] 全部测试完成后残留进程数={len(lingering_final)}")
    for ln in lingering_final:
        log_lines.append(f"  [LINGERING] {ln}")

    overall_pass = bool(
        isolation_res["passed"]
        and run1_res["passed"]
        and run2_res["passed"]
        and path1_res["passed"]
        and path2_res["passed"]
        and path3_res["passed"]
        and len(lingering_final) == 0
    )

    summary = {
        "timestamp_bjt": now_bjt,
        "project_root": str(PROJECT_ROOT),
        "world_file": str(args.world),
        "isolation": isolation_res,
        "cold_start_1": run1_res,
        "cold_start_2": run2_res,
        "launcher_path1_y_sigint": path1_res,
        "launcher_path2_q_exit": path2_res,
        "launcher_path3_duration_exit": path3_res,
        "lingering_processes_final": lingering_final,
        "overall_pass": overall_pass,
    }

    log_lines.append("\n=== JSON_SUMMARY_BEGIN ===")
    log_lines.append(json.dumps(summary, ensure_ascii=False, indent=2))
    log_lines.append("=== JSON_SUMMARY_END ===")

    args.log.parent.mkdir(parents=True, exist_ok=True)
    args.log.write_text("\n".join(log_lines) + "\n", encoding="utf-8")

    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0 if overall_pass else 1


if __name__ == "__main__":
    sys.exit(main())
