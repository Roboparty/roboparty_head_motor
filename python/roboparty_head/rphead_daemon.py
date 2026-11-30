# SPDX-License-Identifier: GPL-3.0
"""Background torque-hold manager and shortcut CLIs (head-enable / head-disable).

Uses ``rphead_controller.HeadController`` (MIT PD servo at 100 Hz) in a detached
background process so the head keeps holding torque after ``head-enable`` exits,
and releases torque cleanly when ``head-disable`` stops the holder.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Any, Sequence

from .rphead_controller import (
    DEFAULT_CONTROL_DT,
    DEFAULT_KD,
    DEFAULT_KP,
    HeadController,
)

DEFAULT_INTERFACE = "can0"
STATE_PREFIX = "roboparty-head-hold-"
STATE_SUFFIX = ".json"
STARTUP_TIMEOUT_S = 5.0
STOP_TIMEOUT_S = 3.0


def _state_dir() -> Path:
    override = os.environ.get("ROBOPARTY_HEAD_STATE_DIR")
    if override:
        path = Path(override)
        path.mkdir(parents=True, exist_ok=True)
        return path
    return Path(tempfile.gettempdir())


def _safe_interface_name(interface: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_.-]", "_", interface.strip())
    if not cleaned:
        raise ValueError("CAN interface name must not be empty")
    return cleaned


def state_file_path(interface: str) -> Path:
    return _state_dir() / f"{STATE_PREFIX}{_safe_interface_name(interface)}{STATE_SUFFIX}"


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def _read_state(path: Path) -> dict[str, Any] | None:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (FileNotFoundError, OSError, json.JSONDecodeError):
        return None


def _is_holder_process_alive(pid: int) -> bool:
    if pid <= 0:
        return False
    proc_cmdline = Path(f"/proc/{pid}/cmdline")
    if Path("/proc").is_dir():
        try:
            raw = proc_cmdline.read_bytes()
        except FileNotFoundError:
            return False
        except PermissionError:
            # Process exists but belongs to another user; assume alive.
            return True
        if not raw:
            return False
        return b"rphead_daemon" in raw
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    except OSError:
        return False
    return True


def _remove_state_if_pid(path: Path, pid: int | None = None) -> None:
    if pid is not None:
        current = _read_state(path)
        if current is not None and current.get("pid") != pid:
            return
    try:
        path.unlink()
    except FileNotFoundError:
        pass


def get_active_holder(interface: str) -> dict[str, Any] | None:
    """Return active holder state for ``interface``, pruning stale state files."""
    path = state_file_path(interface)
    state = _read_state(path)
    if not state:
        return None
    pid = int(state.get("pid", 0))
    if _is_holder_process_alive(pid):
        return state
    _remove_state_if_pid(path, pid)
    return None


def list_active_holders() -> list[dict[str, Any]]:
    holders: list[dict[str, Any]] = []
    for path in sorted(_state_dir().glob(f"{STATE_PREFIX}*{STATE_SUFFIX}")):
        state = _read_state(path)
        if not state:
            continue
        pid = int(state.get("pid", 0))
        if _is_holder_process_alive(pid):
            holders.append(state)
        else:
            _remove_state_if_pid(path, pid)
    return holders


def _format_status_line(status: list[dict[str, Any]]) -> str:
    parts = []
    for item in status:
        if not item.get("present"):
            continue
        parts.append(
            f"{item['name']}(id={item['id']}): {item['deg']:.2f} deg, "
            f"{item['temp_c']:.0f}C, err={item['error']}"
        )
    return "; ".join(parts)


def _resolve_interface(args: argparse.Namespace) -> str:
    positional = getattr(args, "iface_pos", None)
    flag = getattr(args, "interface", None)
    if positional and flag:
        raise ValueError("specify CAN interface either positionally or via -i/--interface, not both")
    return positional or flag or DEFAULT_INTERFACE


def _build_controller(
    interface: str,
    *,
    interface_type: str = "can",
    yaw_id: int = 1,
    pitch_id: int = 2,
    kp: float = DEFAULT_KP,
    kd: float = DEFAULT_KD,
    dt: float = DEFAULT_CONTROL_DT,
) -> HeadController:
    return HeadController(
        can_interface=interface,
        yaw_id=yaw_id,
        pitch_id=pitch_id,
        interface_type=interface_type,
        kp=kp,
        kd=kd,
        control_dt=dt,
    )


def serve_hold(
    interface: str,
    *,
    interface_type: str = "can",
    yaw_id: int = 1,
    pitch_id: int = 2,
    kp: float = DEFAULT_KP,
    kd: float = DEFAULT_KD,
    dt: float = DEFAULT_CONTROL_DT,
    ready_file: Path | None = None,
    stop_event: threading.Event | None = None,
    controller: HeadController | None = None,
) -> int:
    """Run the torque-hold loop until SIGTERM/SIGINT (or ``stop_event``)."""
    stop = stop_event if stop_event is not None else threading.Event()
    state_path = state_file_path(interface)
    pid = os.getpid()

    def _on_signal(_signum: int, _frame: Any) -> None:
        stop.set()

    if threading.current_thread() is threading.main_thread():
        signal.signal(signal.SIGTERM, _on_signal)
        signal.signal(signal.SIGINT, _on_signal)

    ctrl = controller or _build_controller(
        interface,
        interface_type=interface_type,
        yaw_id=yaw_id,
        pitch_id=pitch_id,
        kp=kp,
        kd=kd,
        dt=dt,
    )
    started = False
    try:
        ctrl.init_motors(enable=True)
        started = True
        status = ctrl.status()
        payload = {
            "pid": pid,
            "interface": interface,
            "interface_type": interface_type,
            "yaw_id": yaw_id,
            "pitch_id": pitch_id,
            "kp": kp,
            "kd": kd,
            "dt": dt,
            "started_at": time.time(),
            "status": status,
        }
        _write_json_atomic(state_path, payload)
        if ready_file is not None:
            _write_json_atomic(ready_file, {"ok": True, "pid": pid, "status": status})

        while not stop.wait(0.2):
            thread = getattr(ctrl, "_thread", None)
            if thread is not None and not thread.is_alive():
                break
        return 0
    except BaseException as exc:
        if ready_file is not None and not started:
            try:
                _write_json_atomic(ready_file, {"ok": False, "error": str(exc)})
            except OSError:
                pass
        if ready_file is None:
            print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        try:
            ctrl.deinit_motors()
        finally:
            if started:
                _remove_state_if_pid(state_path, pid)


def start_background_hold(
    interface: str,
    *,
    interface_type: str = "can",
    yaw_id: int = 1,
    pitch_id: int = 2,
    kp: float = DEFAULT_KP,
    kd: float = DEFAULT_KD,
    dt: float = DEFAULT_CONTROL_DT,
    timeout: float = STARTUP_TIMEOUT_S,
) -> tuple[int, dict[str, Any]]:
    """Spawn a detached background process holding head torque.

    Returns ``(exit_code, info_dict)``.
    """
    existing = get_active_holder(interface)
    if existing is not None:
        return 0, {"already_running": True, **existing}

    state_dir = _state_dir()
    ready_file = state_dir / f".{STATE_PREFIX}ready-{os.getpid()}-{time.time_ns()}.json"
    pkg_parent = str(Path(__file__).resolve().parent.parent)
    env = os.environ.copy()
    existing_py = env.get("PYTHONPATH", "")
    py_entries = [p for p in existing_py.split(os.pathsep) if p]
    if pkg_parent not in py_entries:
        py_entries.insert(0, pkg_parent)
    env["PYTHONPATH"] = os.pathsep.join(py_entries)

    cmd = [
        sys.executable,
        "-m",
        "roboparty_head.rphead_daemon",
        "--serve",
        "--interface",
        interface,
        "--interface-type",
        interface_type,
        "--yaw-id",
        str(yaw_id),
        "--pitch-id",
        str(pitch_id),
        "--kp",
        str(kp),
        "--kd",
        str(kd),
        "--dt",
        str(dt),
        "--ready-file",
        str(ready_file),
    ]

    popen_kwargs: dict[str, Any] = {
        "stdin": subprocess.DEVNULL,
        "stdout": subprocess.DEVNULL,
        "stderr": subprocess.PIPE,
        "env": env,
    }
    if os.name == "posix":
        popen_kwargs["start_new_session"] = True
    else:
        popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)

    proc = subprocess.Popen(cmd, **popen_kwargs)
    try:
        deadline = time.monotonic() + max(0.5, timeout)
        while time.monotonic() < deadline:
            ready = _read_state(ready_file)
            if ready is not None:
                if proc.stderr is not None:
                    proc.stderr.close()
                if ready.get("ok"):
                    return 0, {
                        "already_running": False,
                        "pid": ready.get("pid", proc.pid),
                        "interface": interface,
                        "interface_type": interface_type,
                        "status": ready.get("status", []),
                    }
                return 1, {"error": ready.get("error", "failed to enable head motors")}
            rc = proc.poll()
            if rc is not None:
                stderr_text = ""
                if proc.stderr is not None:
                    stderr_text = proc.stderr.read().decode("utf-8", errors="replace").strip()
                    proc.stderr.close()
                msg = stderr_text or f"background holder exited early (code={rc})"
                return 1, {"error": msg}
            time.sleep(0.02)

        # Timed out waiting for feedback/ready signal: terminate the orphan worker.
        proc.terminate()
        try:
            proc.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        if proc.stderr is not None:
            proc.stderr.close()
        return 1, {"error": f"timed out waiting for head motors on {interface}"}
    finally:
        try:
            ready_file.unlink()
        except FileNotFoundError:
            pass


def _terminate_holder(state: dict[str, Any], timeout: float = STOP_TIMEOUT_S) -> tuple[bool, str | None]:
    pid = int(state.get("pid", 0))
    interface = str(state.get("interface", DEFAULT_INTERFACE))
    path = state_file_path(interface)
    if not _is_holder_process_alive(pid):
        _remove_state_if_pid(path, pid)
        return False, None

    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        _remove_state_if_pid(path, pid)
        return False, None
    except PermissionError:
        return False, f"permission denied stopping pid={pid} on {interface} (try with sudo)"

    deadline = time.monotonic() + max(0.1, timeout)
    while time.monotonic() < deadline:
        if not _is_holder_process_alive(pid):
            _remove_state_if_pid(path, pid)
            return True, None
        time.sleep(0.05)

    # Process ignored SIGTERM; force-kill and clean state.
    kill_sig = getattr(signal, "SIGKILL", signal.SIGTERM)
    try:
        os.kill(pid, kill_sig)
    except OSError:
        pass
    _remove_state_if_pid(path, pid)
    return True, "forced_kill"


def stop_background_hold(
    interface: str,
    *,
    interface_type: str = "can",
    yaw_id: int = 1,
    pitch_id: int = 2,
    fallback_unlock: bool = True,
    timeout: float = STOP_TIMEOUT_S,
) -> tuple[int, dict[str, Any]]:
    """Stop the background torque holder for ``interface`` and ensure motors are disabled."""
    state = get_active_holder(interface)
    stopped_pid: int | None = None
    need_fallback = False

    if state is not None:
        stopped_pid = int(state["pid"])
        stopped, note = _terminate_holder(state, timeout=timeout)
        if note and note != "forced_kill":
            return 1, {"error": note}
        if note == "forced_kill":
            need_fallback = True
            interface_type = str(state.get("interface_type", interface_type))
            yaw_id = int(state.get("yaw_id", yaw_id))
            pitch_id = int(state.get("pitch_id", pitch_id))
        elif not stopped:
            need_fallback = fallback_unlock
    else:
        need_fallback = fallback_unlock

    if need_fallback:
        try:
            ctrl = _build_controller(
                interface,
                interface_type=interface_type,
                yaw_id=yaw_id,
                pitch_id=pitch_id,
            )
            ctrl.force_disable()
        except Exception as exc:
            return 1, {"error": f"failed to disable head motors on {interface}: {exc}"}

    return 0, {
        "interface": interface,
        "stopped_pid": stopped_pid,
        "fallback_unlock": need_fallback,
    }


def _add_common_motor_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "iface_pos",
        nargs="?",
        default=None,
        metavar="INTERFACE",
        help=f"CAN interface name (default: {DEFAULT_INTERFACE})",
    )
    parser.add_argument(
        "-i",
        "--interface",
        dest="interface",
        default=None,
        help=f"CAN interface name (default: {DEFAULT_INTERFACE})",
    )
    parser.add_argument(
        "--interface-type",
        choices=("can", "canfd"),
        default="can",
        help="transport: can (classic CAN 2.0, default) or canfd",
    )
    parser.add_argument("--yaw-id", type=int, default=1, help="yaw motor CAN ID (default: 1)")
    parser.add_argument("--pitch-id", type=int, default=2, help="pitch motor CAN ID (default: 2)")


def enable_main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="head-enable",
        description="Enable head motor torque and hold current pose in the background (MIT 100 Hz).",
    )
    _add_common_motor_args(parser)
    parser.add_argument("--kp", type=float, default=DEFAULT_KP, help=f"MIT stiffness (default: {DEFAULT_KP})")
    parser.add_argument("--kd", type=float, default=DEFAULT_KD, help=f"MIT damping (default: {DEFAULT_KD})")
    parser.add_argument("--dt", type=float, default=DEFAULT_CONTROL_DT, help=f"control period in s (default: {DEFAULT_CONTROL_DT})")
    parser.add_argument(
        "--foreground",
        "-f",
        action="store_true",
        help="hold torque in the foreground until Ctrl+C instead of daemonizing",
    )
    args = parser.parse_args(argv)
    try:
        interface = _resolve_interface(args)
    except ValueError as exc:
        parser.error(str(exc))

    if args.foreground:
        existing = get_active_holder(interface)
        if existing is not None:
            print(
                f"head torque hold already active on {interface} (pid={existing['pid']}); "
                f"run 'head-disable {interface}' first",
                file=sys.stderr,
            )
            return 1
        print(f"head torque hold running on {interface} ({args.interface_type}); press Ctrl+C to disable")
        return serve_hold(
            interface,
            interface_type=args.interface_type,
            yaw_id=args.yaw_id,
            pitch_id=args.pitch_id,
            kp=args.kp,
            kd=args.kd,
            dt=args.dt,
        )

    rc, info = start_background_hold(
        interface,
        interface_type=args.interface_type,
        yaw_id=args.yaw_id,
        pitch_id=args.pitch_id,
        kp=args.kp,
        kd=args.kd,
        dt=args.dt,
    )
    if rc != 0:
        print(f"error: {info.get('error', 'failed to enable head torque')}", file=sys.stderr)
        return rc

    summary = _format_status_line(info.get("status", []))
    if info.get("already_running"):
        print(f"head torque already enabled on {interface} (pid={info['pid']})")
    else:
        print(f"head torque enabled on {interface} ({info['interface_type']}, pid={info['pid']})")
    if summary:
        print(f"  {summary}")
    print(f"run 'head-disable {interface}' to release torque (pitch axis droops under gravity)")
    return 0


def disable_main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="head-disable",
        description="Stop background head torque hold and disable the head motors.",
    )
    _add_common_motor_args(parser)
    parser.add_argument(
        "--all",
        action="store_true",
        help="stop all active background head torque holders",
    )
    args = parser.parse_args(argv)

    if args.all:
        holders = list_active_holders()
        if not holders:
            print("no active head torque holders")
            return 0
        rc_all = 0
        for holder in holders:
            iface = str(holder["interface"])
            rc, info = stop_background_hold(
                iface,
                interface_type=str(holder.get("interface_type", args.interface_type)),
                yaw_id=int(holder.get("yaw_id", args.yaw_id)),
                pitch_id=int(holder.get("pitch_id", args.pitch_id)),
            )
            if rc != 0:
                print(f"error: {info.get('error')}", file=sys.stderr)
                rc_all = rc
            else:
                print(f"head torque disabled on {iface} (stopped pid={info['stopped_pid']}; pitch axis droops under gravity)")
        return rc_all

    try:
        interface = _resolve_interface(args)
    except ValueError as exc:
        parser.error(str(exc))

    rc, info = stop_background_hold(
        interface,
        interface_type=args.interface_type,
        yaw_id=args.yaw_id,
        pitch_id=args.pitch_id,
    )
    if rc != 0:
        print(f"error: {info.get('error')}", file=sys.stderr)
        return rc

    if info.get("stopped_pid") is not None:
        print(
            f"head torque disabled on {interface} (stopped pid={info['stopped_pid']}; "
            "pitch axis droops under gravity)"
        )
    else:
        print(f"head torque disabled on {interface} (direct unlock; pitch axis droops under gravity)")
    return 0


def _serve_main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Internal background worker for head-enable.")
    parser.add_argument("--serve", action="store_true", required=True)
    parser.add_argument("--interface", required=True)
    parser.add_argument("--interface-type", choices=("can", "canfd"), default="can")
    parser.add_argument("--yaw-id", type=int, default=1)
    parser.add_argument("--pitch-id", type=int, default=2)
    parser.add_argument("--kp", type=float, default=DEFAULT_KP)
    parser.add_argument("--kd", type=float, default=DEFAULT_KD)
    parser.add_argument("--dt", type=float, default=DEFAULT_CONTROL_DT)
    parser.add_argument("--ready-file", default=None)
    args = parser.parse_args(argv)
    return serve_hold(
        args.interface,
        interface_type=args.interface_type,
        yaw_id=args.yaw_id,
        pitch_id=args.pitch_id,
        kp=args.kp,
        kd=args.kd,
        dt=args.dt,
        ready_file=Path(args.ready_file) if args.ready_file else None,
    )


if __name__ == "__main__":
    sys.exit(_serve_main())
