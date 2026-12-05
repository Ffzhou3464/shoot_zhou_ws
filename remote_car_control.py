"""SSH remote-control helpers for the ShootCar desktop console."""
import base64
import json
import os
import shlex
import shutil
import socket
import subprocess
import sys
import threading
from pathlib import Path

try:
    from PyQt6.QtCore import QThread, pyqtSignal
except ImportError:
    from PyQt5.QtCore import QThread, pyqtSignal


def subprocess_options():
    if sys.platform == "win32":
        return {"creationflags": getattr(subprocess, "CREATE_NO_WINDOW", 0)}
    return {}


def _normalize_subprocess_kwargs(kwargs):
    normalized = dict(kwargs)
    if normalized.pop("capture_output", False):
        if "stdout" in normalized or "stderr" in normalized:
            raise ValueError("stdout and stderr arguments may not be used with capture_output.")
        normalized["stdout"] = subprocess.PIPE
        normalized["stderr"] = subprocess.PIPE
    if "text" in normalized:
        text_mode = normalized.pop("text")
        if text_mode is not None:
            normalized.setdefault("universal_newlines", bool(text_mode))
    normalized.update(subprocess_options())
    return normalized


def run_process(args, **kwargs):
    return subprocess.run(args, **_normalize_subprocess_kwargs(kwargs))


def popen_process(args, **kwargs):
    return subprocess.Popen(args, **_normalize_subprocess_kwargs(kwargs))


def ssh_executable(platform_name=None):
    platform_name = platform_name or sys.platform
    if platform_name == "win32":
        preferred = r"C:\Windows\System32\OpenSSH\ssh.exe"
        if os.path.isfile(preferred):
            return preferred
    return shutil.which("ssh") or "ssh"


def resolve_remote_configuration(args, environ=None):
    environ = os.environ if environ is None else environ
    get = lambda name: getattr(args, name, None)
    config_path = get("remote_config") or environ.get("SHOOT_ZHOU_REMOTE_CONFIG")
    values = {}
    error = ""
    if config_path:
        try:
            parsed = json.loads(Path(config_path).read_text(encoding="utf-8"))
            if isinstance(parsed, dict):
                values = parsed
            else:
                error = "remote-config 根节点必须是 JSON 对象"
        except (OSError, ValueError, TypeError) as exc:
            error = f"读取远程配置失败：{exc}"
    cli = {"remote": get("remote"), "remote_dir": get("remote_dir"),
           "ssh_port": get("ssh_port"), "ssh_key": get("ssh_key"),
           "bridge_port": get("bridge_port")}
    env_names = {"remote": "SHOOT_ZHOU_REMOTE", "remote_dir": "SHOOT_ZHOU_REMOTE_DIR",
                 "ssh_port": "SHOOT_ZHOU_SSH_PORT", "ssh_key": "SHOOT_ZHOU_SSH_KEY",
                 "bridge_port": "SHOOT_ZHOU_BRIDGE_PORT"}
    defaults = {"remote": "", "remote_dir": "~/shoot_zhou_ws_ros2", "ssh_port": 22,
                "ssh_key": "", "bridge_port": 8766}
    config = {}
    for key, default in defaults.items():
        value = cli[key]
        if value is None:
            value = values.get(key)
        if value is None:
            value = environ.get(env_names[key])
        config[key] = default if value is None else value
    config["remote"] = str(config["remote"] or "").strip()
    config["remote_dir"] = str(config["remote_dir"] or defaults["remote_dir"]).strip()
    config["ssh_key"] = str(config["ssh_key"] or "").strip()
    try:
        config["ssh_port"] = int(config["ssh_port"])
        config["bridge_port"] = int(config["bridge_port"])
        if not 1 <= config["ssh_port"] <= 65535 or not 1 <= config["bridge_port"] <= 65535:
            raise ValueError("SSH 与桥接端口必须在 1–65535 之间")
    except (TypeError, ValueError) as exc:
        error = str(exc)
        config["ssh_port"] = defaults["ssh_port"]
        config["bridge_port"] = defaults["bridge_port"]
    if config["remote"].startswith("-") or any(ch.isspace() for ch in config["remote"]):
        error = "远程目标不能以 '-' 开头或包含空白字符"
        config["remote"] = ""
    config["config_path"] = str(config_path or "")
    if config["remote"] and config["bridge_port"] == defaults["bridge_port"]:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            try:
                probe.bind(("127.0.0.1", 8766))
            except OSError:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as free_probe:
                    free_probe.bind(("127.0.0.1", 0))
                    config["bridge_port"] = free_probe.getsockname()[1]
    return config, error


def remote_root_expression(remote_dir):
    remote_dir = str(remote_dir or "~/shoot_zhou_ws_ros2")
    if remote_dir == "~":
        return '"$HOME"'
    if remote_dir.startswith("~/"):
        rest = remote_dir[2:]
        return '"$HOME/"' + shlex.quote(rest) if rest else '"$HOME"'
    return shlex.quote(remote_dir)


def build_ssh_args(config, remote_command=None, extra_options=()):
    args = [ssh_executable(), "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=3",
            "-o", "StrictHostKeyChecking=accept-new"]
    if config.get("ssh_port"):
        args.extend(["-p", str(config["ssh_port"])])
    if config.get("ssh_key"):
        args.extend(["-i", str(config["ssh_key"])])
    args.extend(list(extra_options))
    args.append(str(config["remote"]))
    if remote_command is not None:
        args.append(remote_command)
    return args


def run_remote(config, command, timeout=5, input_text=None):
    return run_process(build_ssh_args(config, command), input=input_text, capture_output=True,
                       text=True, encoding="utf-8", errors="replace", timeout=timeout, check=False)


def remote_bash_command(script):
    return "bash -lc " + shlex.quote(script)


def build_remote_status_script(remote_dir, video_device, container_name):
    lines = [
        "trap 'exit 0' PIPE HUP TERM INT",
        "set -u",
        "root=" + remote_root_expression(remote_dir),
        "video_device=" + shlex.quote(str(video_device)),
        "container_name=" + shlex.quote(str(container_name)),
        'log_dir="$root/real_logs"',
        "declare -A offsets=()",
        "frame_n=0",
        "while :; do",
        "  frame_n=$((frame_n + 1))",
        "  printf 'FRAME\\n' || exit 0",
        "  for item in 'dev_abot:/dev/abot' 'dev_shoot:/dev/shoot' 'dev_rplidar:/dev/rplidar'; do",
        '    key=${item%%:*}; path=${item#*:}',
        '    if [[ -e "$path" ]]; then value=1; else value=0; fi',
        "    printf 'S\\t%s\\t%s\\n' \"$key\" \"$value\"",
        "  done",
        '  if [[ -e "$video_device" ]]; then value=1; else value=0; fi',
        "  printf 'S\\tvideo_selected\\t%s\\n' \"$value\"",
        "  for item in 'imu_calibration:imu_calibration.yaml' 'field_map:field_map.yaml'; do",
        '    key=${item%%:*}; path="$root/real_maps/${item#*:}"',
        '    if [[ -f "$path" ]]; then value=1; else value=0; fi',
        "    printf 'S\\t%s\\t%s\\n' \"$key\" \"$value\"",
        "  done",
        "  if (( frame_n == 1 || frame_n % 10 == 0 )); then",
        "    if docker info >/dev/null 2>&1; then docker_state=ready; else docker_state=offline; fi",
        "  fi",
        '  running=$(docker inspect --format \'{{.State.Running}}\' "$container_name" 2>/dev/null || true)', 
        "  if [[ -n \"$running\" ]]; then container_state=$running; elif [[ ${docker_state:-unknown} == ready ]]; then container_state=stopped; else container_state=unknown; fi",
        "  printf 'S\\tcontainer\\t%s\\n' \"$container_state\"",
        "  printf 'S\\tdocker\\t%s\\n' \"${docker_state:-unknown}\"",
        "  ls -1 /dev/video* 2>/dev/null | while IFS= read -r device; do printf 'V\\t%s\\n' \"$device\"; done",
        "  for name in hardware nav vision control bridge; do",
        '    path="$log_dir/$name.log"',
        '    size=$(stat -c %s "$path" 2>/dev/null || printf 0)',
        '    offset=${offsets[$name]:-0}',
        '    if (( size < offset )); then printf "R\\t%s.log\\n" "$name"; offset=0; fi',
        '    if (( size > offset )); then',
        '      count=$((size - offset)); if (( count > 65536 )); then count=65536; fi',
        '      printf \'L\\t%s\\t\' "$name.log"',
        '      tail -c +$((offset + 1)) "$path" 2>/dev/null | head -c "$count" | base64 -w 0',
        "      printf '\\n'",
        '      offsets[$name]=$((offset + count))',
        "    else offsets[$name]=$offset; fi",
        "  done",
        "  printf 'END\\n' || exit 0",
        "  sleep 0.6",
        "done",
    ]
    return "\n".join(lines)


def parse_remote_status_frame(lines):
    status = {}
    logs = []
    devices = []
    for line in lines:
        parts = line.rstrip("\r\n").split("\t", 2)
        if len(parts) >= 3 and parts[0] == "S":
            status[parts[1]] = parts[2]
        elif len(parts) >= 3 and parts[0] == "L":
            try:
                content = base64.b64decode(parts[2], validate=False).decode("utf-8", errors="replace")
            except (ValueError, TypeError):
                continue
            if content:
                logs.append((parts[1], content))
        elif len(parts) >= 2 and parts[0] == "R":
            logs.append((parts[1], "\x00RESET\x00"))
        elif len(parts) >= 2 and parts[0] == "V":
            devices.append(parts[1])
    status["video_devices"] = devices
    return status, logs


class RemoteStatusWorker(QThread):
    frame_received = pyqtSignal(object)
    log_received = pyqtSignal(str, str)
    connection_state = pyqtSignal(str)

    def __init__(self, config, video_device, container_name, parent=None):
        super().__init__(parent)
        self.config = dict(config)
        self.video_device = str(video_device)
        self.container_name = str(container_name)
        self._lock = threading.Lock()
        self._process = None
        self._restart = threading.Event()

    def set_video_device(self, device):
        device = str(device)
        with self._lock:
            if device == self.video_device:
                return
            self.video_device = device
        self.reset_log_offsets()

    def reset_log_offsets(self):
        with self._lock:
            process = self._process
        self._restart.set()
        if process is not None and process.poll() is None:
            process.terminate()

    def _emit_log_reset(self):
        for name in ("hardware", "nav", "vision", "control", "bridge"):
            self.log_received.emit(name + ".log", "\x00RESET\x00")

    def stop(self):
        self.requestInterruption()
        self._restart.set()
        with self._lock:
            process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=0.6)
            except subprocess.TimeoutExpired:
                process.kill()

    def run(self):
        while not self.isInterruptionRequested():
            self._restart.clear()
            with self._lock:
                device = self.video_device
            script = build_remote_status_script(self.config["remote_dir"], device, self.container_name)
            try:
                process = popen_process(
                    build_ssh_args(self.config, remote_bash_command(script)),
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
                    encoding="utf-8", errors="replace", bufsize=1,
                )
            except OSError:
                self.connection_state.emit("等待 SSH")
                self._restart.wait(1.5)
                self._restart.clear()
                continue
            with self._lock:
                self._process = process
            self.connection_state.emit("正在连接 SSH")
            frame_lines = []
            in_frame = False
            first_frame = True
            try:
                for raw_line in iter(process.stdout.readline, ""):
                    if self.isInterruptionRequested() or self._restart.is_set():
                        break
                    line = raw_line.rstrip("\r\n")
                    if line == "FRAME":
                        frame_lines = []
                        in_frame = True
                    elif line == "END" and in_frame:
                        status, logs = parse_remote_status_frame(frame_lines)
                        if first_frame:
                            self._emit_log_reset()
                            first_frame = False
                        self.frame_received.emit(status)
                        for logfile, content in logs:
                            self.log_received.emit(logfile, content)
                        self.connection_state.emit("SSH 已连接")
                        frame_lines = []
                        in_frame = False
                    elif in_frame:
                        frame_lines.append(line)
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=0.5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                with self._lock:
                    if self._process is process:
                        self._process = None
            if self.isInterruptionRequested():
                break
            if self._restart.is_set():
                self._restart.clear()
                continue
            self.connection_state.emit("等待 SSH")
            self._restart.wait(1.5)
            self._restart.clear()


class RemoteTunnelWorker(QThread):
    connection_state = pyqtSignal(str)

    def __init__(self, config, local_port, parent=None):
        super().__init__(parent)
        self.config = dict(config)
        self.local_port = int(local_port)
        self._lock = threading.Lock()
        self._process = None
        self._stop_event = threading.Event()

    def stop(self):
        self.requestInterruption()
        self._stop_event.set()

    def run(self):
        forward = f"127.0.0.1:{self.local_port}:127.0.0.1:8766"
        extra = ["-N", "-o", "ExitOnForwardFailure=yes", "-L", forward]
        while not self.isInterruptionRequested():
            try:
                process = popen_process(
                    build_ssh_args(self.config, extra_options=extra),
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
            except OSError as exc:
                self.connection_state.emit(f"SSH 隧道不可用：{exc}")
                self._stop_event.wait(1.5)
                continue
            with self._lock:
                self._process = process
            self.connection_state.emit("SSH 隧道连接中")
            ready_emitted = False
            while not self.isInterruptionRequested() and not self._stop_event.wait(0.25) and process.poll() is None:
                if not ready_emitted:
                    try:
                        with socket.create_connection(("127.0.0.1", self.local_port), timeout=0.25):
                            self.connection_state.emit("已就绪")
                            ready_emitted = True
                    except OSError:
                        pass
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=0.6)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=1.0)
            with self._lock:
                if self._process is process:
                    self._process = None
            if not self.isInterruptionRequested():
                self.connection_state.emit("SSH 隧道断开，重连中")
                self._stop_event.wait(1.5)


class RemoteStartPreflightWorker(QThread):
    completed = pyqtSignal(bool, str)

    def __init__(self, config, container_name, parent=None):
        super().__init__(parent)
        self.config = dict(config)
        self.container_name = str(container_name)
        self._lock = threading.Lock()
        self._process = None

    def stop(self):
        self.requestInterruption()
        with self._lock:
            process = self._process
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                process.kill()

    def run(self):
        name = shlex.quote(self.container_name)
        root = remote_root_expression(self.config["remote_dir"])
        script = "\n".join((
            "set -u",
            "if ! docker info >/dev/null 2>&1; then echo DOCKER_UNAVAILABLE >&2; exit 20; fi",
            "inspect_error=$(mktemp) || exit 23",
            f"if running=$(docker inspect --format '{{{{.State.Running}}}}' {name} 2>\"$inspect_error\"); then",
            "  rm -f -- \"$inspect_error\"",
            "  if [[ \"$running\" == true ]]; then echo CONTAINER_ALREADY_RUNNING >&2; exit 21; fi",
            "else",
            "  detail=$(cat \"$inspect_error\"); rm -f -- \"$inspect_error\"",
            "  case \"$detail\" in *\"No such object\"*|*\"No such container\"*) ;; *) printf '%s\\n' \"$detail\" >&2; exit 22;; esac",
            "fi",
            f"root={root}; mkdir -p \"$root/real_logs\" || exit 24",
            'for name in hardware nav vision control bridge; do : > "$root/real_logs/$name.log" || exit 24; done',
            "printf PREFLIGHT_OK\\n",
        ))
        try:
            process = popen_process(
                build_ssh_args(self.config, remote_bash_command(script)),
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, encoding="utf-8", errors="replace",
            )
        except OSError as exc:
            if not self.isInterruptionRequested():
                self.completed.emit(False, f"SSH launch failed: {exc}")
            return
        with self._lock:
            self._process = process
        try:
            try:
                stdout, stderr = process.communicate(timeout=12)
            except subprocess.TimeoutExpired:
                process.kill()
                stdout, stderr = process.communicate()
                if not self.isInterruptionRequested():
                    self.completed.emit(False, "SSH startup preflight timed out after 12 seconds")
                return
        finally:
            with self._lock:
                if self._process is process:
                    self._process = None
        if self.isInterruptionRequested():
            return
        if process.returncode == 0:
            self.completed.emit(True, "Remote Docker is ready; old logs cleared.")
        else:
            detail = (stderr or stdout).strip()
            self.completed.emit(False, detail or f"Remote startup preflight failed with exit code {process.returncode}")


class RemoteSettingsWorker(QThread):
    completed = pyqtSignal(object, object, str)

    def __init__(self, config, fetch_settings=True, parent=None):
        super().__init__(parent)
        self.config = dict(config)
        self.fetch_settings = bool(fetch_settings)

    def run(self):
        script = "root=" + remote_root_expression(self.config["remote_dir"]) + "; "
        if self.fetch_settings:
            script += ('if [[ -r "$root/real_maps/vision_settings.json" ]]; then '
                       "printf 'JSON\\t'; base64 -w 0 \"$root/real_maps/vision_settings.json\"; "
                       "printf '\\n'; fi; ")
        script += ("ls -1 /dev/video* 2>/dev/null | while IFS= read -r device; do "
                   "printf 'DEVICE\\t%s\\n' \"$device\"; done")
        try:
            result = run_remote(self.config, remote_bash_command(script), timeout=8)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit({}, [], f"SSH settings query failed: {exc}")
            return
        if result.returncode != 0:
            detail = (result.stderr or result.stdout).strip()
            self.completed.emit({}, [], f"SSH settings query failed: {detail or 'connection unavailable'}")
            return
        settings = {}
        devices = []
        for line in result.stdout.splitlines():
            if line.startswith("JSON\t"):
                try:
                    raw = base64.b64decode(line.split("\t", 1)[1]).decode("utf-8")
                    parsed = json.loads(raw)
                    if isinstance(parsed, dict):
                        settings = parsed
                except (ValueError, UnicodeError, json.JSONDecodeError):
                    self.completed.emit({}, [], "Invalid remote vision settings JSON")
                    return
            elif line.startswith("DEVICE\t"):
                devices.append(line.split("\t", 1)[1])
        self.completed.emit(settings, devices, "")


class RemoteSaveVisionWorker(QThread):
    completed = pyqtSignal(bool, str)

    def __init__(self, config, settings, parent=None):
        super().__init__(parent)
        self.config = dict(config)
        self.settings = dict(settings)

    def run(self):
        root = remote_root_expression(self.config["remote_dir"])
        script = (f'root={root}; mkdir -p "$root/real_maps" && '
                  'tmp="$root/real_maps/vision_settings.json.tmp" && cat > "$tmp" && '
                  'mv -f -- "$tmp" "$root/real_maps/vision_settings.json"')
        payload = json.dumps(self.settings, ensure_ascii=False, indent=2) + "\n"
        try:
            result = run_remote(self.config, remote_bash_command(script), timeout=8, input_text=payload)
        except (OSError, subprocess.TimeoutExpired) as exc:
            self.completed.emit(False, f"SSH vision settings write failed: {exc}")
            return
        if result.returncode != 0:
            self.completed.emit(False, f"SSH vision settings write failed: {(result.stderr or result.stdout).strip()}")
        else:
            self.completed.emit(True, "Remote vision_settings.json updated atomically.")
