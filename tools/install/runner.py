"""Installation execution. Commands are argv arrays; no user-controlled shell code"""

from contextlib import contextmanager
from datetime import datetime, timezone
import codecs
import fcntl
import json
import os
from pathlib import Path
from types import SimpleNamespace
import platform
import select
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import time

from provenance import (check_profile_paths, installed_content, native_inputs, profile_defaults,
                        profile_hashes, recovery_command)


class InstallError(RuntimeError):
    pass


def atomic_write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(prefix=path.name + ".", dir=path.parent)
    try:
        with os.fdopen(fd, "w") as stream:
            stream.write(text)
        os.replace(name, path)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def replace_profile(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        shutil.copy2(source, temporary)
        os.replace(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)


@contextmanager
def preserve_profiles(runner):
    """Keep local edits outside the prefix during CMake install and clean rebuilds"""
    if runner.plan.robot != 'dm_arm':
        yield
        return
    root, prefix, state = runner.root.resolve(), runner.prefix, runner.state
    if prefix.parent != root / 'install/unified' or state.resolve() != root / '.install':
        raise InstallError('内置配置安装路径不在当前工作区')
    defaults = profile_defaults(root)
    check_profile_paths(prefix, defaults, ros2=runner.plan.ros2, allow_missing=True)
    incoming = profile_hashes(defaults)
    # The active manifest may refer to another preset, e.g. a build without RL
    record = state / f'profile-defaults-{prefix.name}.json'
    if record.is_symlink():
        raise InstallError(f'内置配置记录不能是符号链接：{record}')
    try:
        previous = json.loads(record.read_text()) if record.is_file() else {}
    except ValueError as error:
        raise InstallError(f'内置配置记录无法读取：{record}') from error
    if not isinstance(previous, dict):
        raise InstallError(f'内置配置记录无效：{record}')
    # v0.6.3 predates the per-prefix receipt and has no Seeed catalogue entries
    previous.setdefault('share/serial_arm_robot_profiles/config/robot_profiles.yaml',
                        'd7d5b9140f38478737f0be7698a252b3f97c0b2648e13bb832e570592a8316d1')
    backup = Path(tempfile.mkdtemp(prefix=f'profiles-{prefix.name}-', dir=state))
    saved = {}
    for name in defaults:
        path = prefix / name
        if path.is_file():
            saved[name] = backup / name
            saved[name].parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, saved[name])
    original = profile_hashes(saved)
    # Preserve any difference from an unknown baseline conservatively
    edited = {name for name, value in original.items()
              if value != previous.get(name, incoming[name]) and value != incoming[name]}
    completed = False
    try:
        yield
        check_profile_paths(prefix, defaults, ros2=runner.plan.ros2)
        if profile_hashes(defaults) != incoming:
            raise InstallError('安装期间内置配置发生变化，请重新执行安装')
        completed = True
    finally:
        # Restore before verifying or committing the new installation
        # Keep the private backup for recovery if any replacement itself fails
        failures = []
        for name, source in defaults.items():
            if not completed and name not in saved:
                continue
            try:
                check_profile_paths(prefix, {name: source}, ros2=runner.plan.ros2, allow_missing=True)
                target = prefix / name
                desired = saved[name] if not completed or name in edited else source
                # Replace the link itself so later GUI edits cannot write through to the checkout
                if target.is_symlink() or not target.is_file() or target.read_bytes() != desired.read_bytes():
                    replace_profile(desired, target)
            except OSError as error:
                failures.append(f'{name}: {error}')
        if failures:
            raise InstallError(f'部分配置无法恢复，已保留备份 {backup}\n' + '\n'.join(failures))
        shutil.rmtree(backup)
    atomic_write(record, json.dumps(incoming, indent=2) + '\n')
    if edited:
        print('已保留本地内置配置：' + '、'.join(sorted(edited)), flush=True)


def rosdep_failure_hint(message):
    """Return actionable advice without silently bypassing unresolved dependencies"""
    lower = message.lower()
    if "package version" in lower or "version conventions" in lower:
        return (
            "先检查 package.xml 的 <version> 是否为 1.2.3 这样的 X.Y.Z 数字格式，"
            "不要写 Git Tag 格式 v1.2.3"
        )
    if (
        "cannot locate rosdep definition" in lower
        or "no rosdep rule" in lower
        or "no definition of" in lower
        or "no definition for" in lower
    ):
        return (
            "存在无法解析的 rosdep 依赖键，检查失败日志中对应的 ROS 包与依赖名称，"
            "核对 ROS_DISTRO、rosdep 规则和 package.xml；不要盲目 --skip-keys"
        )
    if (
        "rosdep database" in lower
        or "cache" in lower
        and "rosdep" in lower
        or "unable to download" in lower
        or "timed out" in lower
        or "name or service not known" in lower
        or "failed to fetch" in lower
    ):
        return (
            "检查 ROS 源、网络和 ~/.ros/rosdep/sources.cache；网络恢复后单独运行 "
            "rosdep update --rosdistro <ROS_DISTRO>，再重试安装"
        )
    if (
        "unable to locate package" in lower
        or "failed to install" in lower
        or "apt-get" in lower
        and "failed" in lower
    ):
        return (
            "rosdep 解析后系统包安装失败，检查失败日志里的 apt 包名与 Ubuntu/ROS2 软件源，"
            "可用 apt-cache policy <包名> 检查是否有候选版本"
        )
    if "permission denied" in lower or "sudo:" in lower:
        return "检查 sudo 权限与终端交互模式，--yes 不等于 sudo 免密"
    return (
        "检查上面 rosdep-install.log 的原始错误；先修复 package.xml、依赖键或软件源，"
        "不要直接忽略失败依赖"
    )


def standalone_env(env):
    env = env.copy()
    denied = set(
        (env.get("AMENT_PREFIX_PATH", "") + ":" + env.get("COLCON_PREFIX_PATH", ""))
        .replace(";", ":")
        .split(":")
    )
    env["CMAKE_PREFIX_PATH"] = ":".join(
        p
        for p in env.get("CMAKE_PREFIX_PATH", "").replace(";", ":").split(":")
        if p and p not in denied and not p.startswith("/opt/ros/")
    )
    for name in (
        "AMENT_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "ROS_DISTRO",
        "ROS_VERSION",
        "ROS_PYTHON_VERSION",
    ):
        env.pop(name, None)
    return env


def native_python_paths(prefix, library_paths, python, env=None):
    """Expose only this interpreter's ABI from Core and native dependency roots."""
    environment = standalone_env(env or os.environ)
    result = subprocess.run([str(python), '-I', '-c',
        'import sys; print(str(sys.version_info.major)+"."+str(sys.version_info.minor))'],
        env=environment, capture_output=True, text=True, timeout=5)
    abi = result.stdout.strip()
    if result.returncode or len(abi.split('.')) != 2 or not all(x.isdigit() for x in abi.split('.')):
        raise InstallError(f'无法读取后端 Python ABI：{python}\n{result.stderr.strip()}')
    ros_prefixes = [Path(value) for key in ('AMENT_PREFIX_PATH', 'COLCON_PREFIX_PATH')
                    for value in (env or os.environ).get(key, '').split(os.pathsep) if value]
    def ros_path(folder):
        return str(folder).startswith('/opt/ros/') or any(folder == base or base in folder.parents for base in ros_prefixes)
    roots = [Path(prefix) / folder for folder in ('lib', 'lib64', 'local/lib', 'python-venv/lib')] if prefix else []
    for value in library_paths:
        folder = Path(value)
        if ros_path(folder):
            continue
        roots.append(folder)
        for parent in (folder, *folder.parents):
            if parent.name in ('lib', 'lib64'):
                roots.append(parent)
                break
    modules = [folder / ('python' + abi) / site for folder in roots for site in ('site-packages', 'dist-packages')]
    return list(dict.fromkeys(folder for folder in modules if folder.is_dir()))


class Runner:
    def __init__(self, plan):
        self.plan = plan
        self.root = Path(plan.root)
        self.key = plan.install_key
        self.build = self.root / "build/unified" / self.key
        self.prefix = self.root / "install/unified" / self.key
        self.logs = (
            self.root / "log/unified" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        )
        self.state = self.root / ".install"
        self.env = os.environ.copy()
        self.env["JOBS"] = str(plan.jobs)
        self.env["CMAKE_BUILD_PARALLEL_LEVEL"] = str(plan.jobs)
        self.env["MAKEFLAGS"] = f"-j{plan.jobs} -l{plan.jobs}"
        self.env["SERIAL_ARM_ALLOW_SOURCE_BUILD"] = (
            "1" if plan.allow_source_build else "0"
        )
        self.stage = "preflight"
        self.setup = self.prefix / "setup.bash"
        self.python = None
        self.ros_setup = Path("/opt/ros") / plan.ros_distro / "setup.bash"

    def run(self, label, argv, *, env=None, source=None, terminal=False):
        self.stage = label
        self.logs.mkdir(parents=True, exist_ok=True)
        log = self.logs / (label + ".log")
        cmd = list(map(str, argv))
        if source:
            cmd = [
                "bash",
                "-c",
                'source "$1" || exit; shift; exec "$@"',
                "serial-arm-install",
                str(source),
                *cmd,
            ]
        print(f"[{label}] {shlex.join(cmd)}\n  日志：{log}", flush=True)
        # sudo reads passwords from /dev/tty, never from the log pipe
        # Keep dependency commands in the foreground terminal session and tee
        # their output so prompts remain visible even without a trailing newline
        with log.open("wb") as output:
            proc = subprocess.Popen(
                cmd,
                cwd=self.root,
                env=env or self.env,
                stdout=subprocess.PIPE if terminal else output,
                stderr=subprocess.STDOUT,
                start_new_session=not terminal,
            )
            try:
                if terminal:
                    decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")
                    report_at = time.monotonic() + 15
                    try:
                        while True:
                            ready, _, _ = select.select([proc.stdout], [], [], 1)
                            if ready:
                                chunk = os.read(proc.stdout.fileno(), 65536)
                                if not chunk:
                                    sys.stdout.write(decoder.decode(b"", final=True))
                                    sys.stdout.flush()
                                    break
                                output.write(chunk)
                                output.flush()
                                sys.stdout.write(decoder.decode(chunk))
                                sys.stdout.flush()
                            if time.monotonic() >= report_at:
                                print(
                                    f"[{label}] 正在执行（完整输出见日志）", flush=True
                                )
                                report_at = time.monotonic() + 15
                    finally:
                        proc.stdout.close()
                while True:
                    try:
                        code = proc.wait(timeout=15)
                        break
                    except subprocess.TimeoutExpired:
                        print(f"[{label}] 正在执行…（完整输出见日志）", flush=True)
            except BaseException:
                # Foreground commands share our process group and also receive
                # terminal Ctrl+C, so never signal that group from the parent
                try:
                    if terminal:
                        if proc.poll() is None:
                            proc.terminate()
                    else:
                        os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    if terminal:
                        proc.kill()
                    else:
                        os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                raise
        if code:
            tail = "\n".join(log.read_text(errors="replace").splitlines()[-35:])
            if terminal and not sys.stdin.isatty() and "sudo:" in tail:
                tail += "\n系统依赖需要 sudo 权限，--yes 只跳过安装确认\n请在终端运行安装器，或准备好依赖后使用 --skip-system-deps"
            raise InstallError(
                f"{label} 失败（退出码 {code}）\n{tail}\n完整日志：{log}"
            )

    def apt(self, packages):
        if self.plan.skip_system_deps:
            return
        if not shutil.which("apt-get"):
            raise InstallError(
                "自动系统依赖安装支持 apt；请自行准备依赖后使用 --skip-system-deps"
            )
        prefix = (
            []
            if os.geteuid() == 0
            else ["sudo"] + ([] if sys.stdin.isatty() else ["-n"])
        )
        if prefix and not shutil.which("sudo"):
            raise InstallError("需要 sudo 安装系统依赖；或使用 --skip-system-deps")
        try:
            self.run("apt-update", [*prefix, "apt-get", "update"], terminal=True)
            self.run(
                "apt-install",
                [*prefix, "apt-get", "install", "-y", *packages],
                terminal=True,
            )
        except InstallError as error:
            if (
                prefix
                and not sys.stdin.isatty()
                and "sudo:" in str(error)
                and "--yes" not in str(error)
            ):
                raise InstallError(
                    f"{error}\n--yes 只跳过安装确认，sudo 仍需已授权的凭据或免密权限\n请在终端运行安装器，或准备好依赖后使用 --skip-system-deps"
                ) from error
            raise

    def preflight(self):
        if platform.system() != "Linux":
            raise InstallError("当前安装执行仅支持 Linux")
        manifest_file = self.state / 'manifest.json'
        manifest = json.loads(manifest_file.read_text()) if manifest_file.is_file() else {}
        relocated = manifest.get('root') and Path(manifest['root']).resolve() != self.root.resolve()
        if relocated and not self.plan.clean_rebuild:
            raise InstallError('源码目录已迁移，旧构建缓存和绝对安装链接不能复用\n'
                               + recovery_command(self.root, manifest))
        if self.plan.ros2 and not self.ros_setup.is_file():
            raise InstallError(
                f"未检测到 {self.ros_setup}；请先安装 ROS2 {self.plan.ros_distro}，或选择 standalone"
            )
        if self.plan.rl and self.plan.rl_prefix and not Path(self.plan.rl_prefix).is_dir():
            raise InstallError(f"Robotics Library 安装前缀不存在：{self.plan.rl_prefix}")
        # Reject invalid package.xml metadata before apt update/install or rosdep update
        try:
            paths = self.plan.package_paths()
        except ValueError as error:
            raise InstallError(f"安装前 ROS 包检查未通过\n{error}") from error
        if self.plan.ros2:
            print(
                f"[preflight] ROS 包元数据检查通过（{len(paths)} 个），准备安装依赖",
                flush=True,
            )
        if self.plan.gui:
            from gui import preflight_gui

            preflight_gui()

    def clean_configuration(self):
        """Only discard this selected configuration's generated native outputs"""
        if not self.plan.clean_rebuild:
            return
        for directory in (self.build, self.prefix):
            if directory.is_symlink():
                directory.unlink()
            elif directory.exists():
                shutil.rmtree(directory)

    def native(self):
        self.apt(
            [
                "build-essential",
                "cmake",
                "python3-venv",
                "python3-dev",
                "libyaml-cpp-dev",
                "libeigen3-dev",
            ]
        )
        for command in ("cmake", "c++"):
            if not shutil.which(command):
                raise InstallError(f"缺少 {command}；请准备构建工具后重试")
        self.env.update(
            CORE_BUILD_DIR=str(self.build / "core"),
            CONAN_DIR=str(self.build / "conan"),
            BOOTSTRAP_BUILD_ROOT=str(self.build),
            INSTALL_PREFIX=str(self.prefix),
        )
        argv = ["bash", self.root / "tools/bootstrap_standalone.sh"]
        if self.plan.robot == "dm_arm":
            argv += ["--robot", "dm_arm"]
        if not self.plan.terminal:
            argv += ["--without-terminal"]
        try:
            self.run("standalone-build", argv)
        except InstallError as error:
            if "required command not found: conan" not in str(
                error
            ) and "Conan 2 is required" not in str(error):
                raise
            # System packages were incomplete. Provision Conan only now, in an
            # isolated venv; do not modify the user's global Python environment
            venv = self.state / "tools-venv"
            self.run("conan-venv", [sys.executable, "-m", "venv", str(venv)])
            self.run(
                "conan-install",
                [venv / "bin/python", "-m", "pip", "install", "conan>=2.1,<3"],
            )
            self.env["PATH"] = str(venv / "bin") + os.pathsep + self.env.get("PATH", "")
            self.run("standalone-build-retry", argv)
        if self.plan.python:
            self.wheel()

    def robotics_library(self):
        """Build the optional adapter against this generation's installed Core"""
        self.apt(["liburdfdom-dev", "nlohmann-json3-dev", "libxslt1-dev"])
        env = standalone_env(self.env)
        build = self.build / "serial_arm_rl"
        prefixes = [str(self.prefix), self.plan.rl_prefix, *env["CMAKE_PREFIX_PATH"].split(os.pathsep)]
        search = ";".join(dict.fromkeys(p for p in prefixes if p))
        command = [
            "cmake", "-S", self.root / "src/serial_arm/bringup/robotics_library", "-B", build,
            "-DCMAKE_BUILD_TYPE=Release", f"-DCMAKE_INSTALL_PREFIX={self.prefix}",
            f"-DCMAKE_PREFIX_PATH={search}", "-URL_DIR", "-Userial_arm_core_DIR",
        ]
        if not self.plan.ros2:
            cache = (self.build / "core/CMakeCache.txt").read_text()
            for line in cache.splitlines():
                if line.startswith("CMAKE_TOOLCHAIN_FILE:") and line.partition("=")[2]:
                    command.append("-DCMAKE_TOOLCHAIN_FILE=" + line.partition("=")[2])
        self.run("rl-configure", command, env=env)
        # A requested SDK must not silently fall back to a different system install
        if self.plan.rl_prefix:
            cache = (build / "CMakeCache.txt").read_text()
            selected = next((line.partition("=")[2] for line in cache.splitlines() if line.startswith("RL_DIR:")), "")
            if not selected or not Path(selected).resolve().is_relative_to(self.plan.rl_prefix):
                raise InstallError(f"未从指定的 --rl-prefix 加载 Robotics Library：{self.plan.rl_prefix}")
        self.run("rl-build", ["cmake", "--build", build, "--parallel", self.plan.jobs], env=env)
        self.run("rl-install", ["cmake", "--install", build, "--prefix", self.prefix], env=env)

    def wheel(self):
        venv = self.prefix / "python-venv"
        self.run("python-venv", [sys.executable, "-m", "venv", str(venv)])
        self.python = venv / "bin/python"
        env = standalone_env(self.env)
        # Read actual bootstrap cache to distinguish system dependencies from
        # Conan. A leftover Conan toolchain must not select a stale runtime
        cache = (self.build / "core/CMakeCache.txt").read_text()
        if (
            "CMAKE_TOOLCHAIN_FILE:FILEPATH=" in cache
            or "CMAKE_TOOLCHAIN_FILE:UNINITIALIZED=" in cache
        ):
            env["CMAKE_ARGS"] = shlex.join(
                [
                    "-DCMAKE_TOOLCHAIN_FILE="
                    + str(self.build / "conan/conan_toolchain.cmake"),
                    "-DBUILD_TESTING=OFF",
                ]
            )
        else:
            env["CMAKE_ARGS"] = "-DBUILD_TESTING=OFF"
        env["CMAKE_BUILD_PARALLEL_LEVEL"] = str(self.plan.jobs)
        self.run(
            "python-build-deps",
            [
                self.python,
                "-m",
                "pip",
                "install",
                "scikit-build-core>=0.10",
                "numpy>=1.24",
            ],
            env=env,
        )
        self.run(
            "python-wheel",
            [
                self.python,
                "-m",
                "pip",
                "install",
                "--no-build-isolation",
                "--force-reinstall",
                "--no-deps",
                self.root / "src/serial_arm/core/python",
            ],
            env=env,
            source=self.setup,
        )

    def ros(self):
        self.apt(
            [
                "build-essential",
                "cmake",
                "python3-colcon-common-extensions",
                "python3-rosdep",
            ]
            + (["python3-dev", "python3-numpy"] if self.plan.python else [])
        )
        paths = self.plan.package_paths()
        if not self.plan.skip_system_deps:
            if not Path("/etc/ros/rosdep/sources.list.d/20-default.list").is_file():
                prefix = (
                    []
                    if os.geteuid() == 0
                    else ["sudo"] + ([] if sys.stdin.isatty() else ["-n"])
                )
                self.run("rosdep-init", prefix + ["rosdep", "init"], terminal=True)
            update = ["rosdep", "update", "--rosdistro", self.plan.ros_distro]
            if os.geteuid() == 0:
                update.append("--include-eol-distros")
            try:
                self.run("rosdep-update", update, source=self.ros_setup)
            except InstallError as error:
                raise InstallError(
                    f"{error}\n\n[rosdep 更新失败] 检查 ROS 源与网络连接，"
                    "修复后重新执行 rosdep update，不能在依赖索引不可用时跳过校验"
                ) from error
            types = [
                value
                for kind in (
                    "build",
                    "buildtool",
                    "build_export",
                    "buildtool_export",
                    "exec",
                )
                for value in ("--dependency-types", kind)
            ]
            cmd = [
                "rosdep",
                "install",
                "--from-paths",
                *paths,
                "--ignore-src",
                "-y",
                "--rosdistro",
                self.plan.ros_distro,
                *types,
            ]
            if not self.plan.python:
                cmd += ["--skip-keys", "ament_cmake_python python3-dev python3-numpy"]
            try:
                self.run("rosdep-install", cmd, source=self.ros_setup, terminal=True)
            except InstallError as error:
                raise InstallError(
                    f"{error}\n\n[rosdep 排查建议] {rosdep_failure_hint(str(error))}\n"
                    "可以单独用相同参数重试 rosdep，不需要重新执行完整安装器"
                ) from error
        colcon = ["colcon", "--log-base", str(self.logs / "colcon")]
        build = [
            "build",
            "--base-paths",
            *paths,
            "--build-base",
            str(self.build),
            "--install-base",
            str(self.prefix),
            "--merge-install",
            "--symlink-install",
            "--parallel-workers",
            str(self.plan.jobs),
            "--cmake-args",
            "-DCMAKE_BUILD_TYPE=Release",
            "-DSERIAL_ARM_ENABLE_ROS2=ON",
            "-DSERIAL_ARM_BUILD_PYTHON=" + ("ON" if self.plan.python else "OFF"),
            "-DSERIAL_ARM_BUILD_TERMINAL=" + ("ON" if self.plan.terminal else "OFF"),
            "-DBUILD_TESTING=OFF",
        ]
        self.run("ros2-build", colcon + build, source=self.ros_setup)
        if self.plan.python:
            self.python = Path("/usr/bin/python3")

    def dependency_library_paths(self):
        # CMake records the native dependency prefix even when the build host
        # also has ROS installed; do not import ROS paths into Core's runtime
        paths = set()
        caches = [self.build / "core/CMakeCache.txt", self.build / "serial_arm_core/CMakeCache.txt"]
        keys = ("pinocchio_DIR:", "coal_DIR:", "eigenpy_DIR:")
        if self.plan.rl:
            caches.append(self.build / "serial_arm_rl/CMakeCache.txt")
            keys += ("RL_DIR:",)
        for cache in caches:
            if not cache.is_file(): continue
            for line in cache.read_text().splitlines():
                if line.startswith(keys) and "=" in line:
                    directory = Path(line.split("=", 1)[1])
                    for parent in directory.parents:
                        if parent.name in ("lib", "lib64") and parent.is_dir() and not str(parent).startswith("/opt/ros/"):
                            paths.add(str(parent))
                            break
        if not self.plan.ros2 and self.setup.is_file():
            # Conan can resolve each transitive dependency from a different
            # cache prefix; record the bootstrap's complete native runenv
            result = subprocess.run(['bash', '-c', 'source "$1" >/dev/null || exit; printf %s "${LD_LIBRARY_PATH:-}"',
                                     'serial-arm-native', str(self.setup)],
                                    env=standalone_env(self.env), capture_output=True, text=True, timeout=15)
            if result.returncode == 0:
                paths.update(p for p in result.stdout.split(os.pathsep) if p and Path(p).is_dir()
                             and not p.startswith('/opt/ros/'))
        return sorted(paths)

    def setup_text(self):
        lines = ["#!/usr/bin/env bash", "# Native Core environment; ROS adapters are loaded separately"]
        if not self.plan.ros2:
            # The standalone bootstrap also records a Conan dependency runtime
            lines.append("source " + shlex.quote(str(self.setup)) + " || return")
        dependencies = self.dependency_library_paths()
        python_modules = native_python_paths(self.prefix, dependencies, self.python or sys.executable, self.env)
        for key, values in (
            ("CMAKE_PREFIX_PATH", [p for p in (self.prefix, self.plan.rl_prefix) if p] if self.plan.rl else []),
            ("PATH", [self.prefix / "bin"]),
            ("LD_LIBRARY_PATH", [self.prefix / "lib", self.prefix / "lib64", *dependencies]),
            ("SERIAL_ARM_RESOURCE_PATH", [self.prefix]),
            ("PYTHONPATH", python_modules),
        ):
            if values:
                lines.append("export " + key + "=" + shlex.quote(os.pathsep.join(map(str, values)))
                             + '${' + key + ':+:"${' + key + '}"}')
        if self.plan.python and not self.plan.ros2:
            lines.append("source " + shlex.quote(str(self.prefix / "python-venv/bin/activate")) + " || return")
        return "\n".join(lines) + "\n"

    def ros_setup_text(self):
        if not self.plan.ros2:
            return "#!/usr/bin/env bash\necho '未安装 ROS2 适配层，请运行 ./install.sh --preset ros2 --yes' >&2\nreturn 1\n"
        return ("#!/usr/bin/env bash\nsource " + shlex.quote(str(self.ros_setup)) + " || return\nsource "
                + shlex.quote(str(self.prefix / "local_setup.bash")) + " || return\n")

    def verify(self):
        if not self.setup.is_file():
            raise InstallError(f"构建未生成环境入口：{self.setup}")
        lib = list(self.prefix.glob("lib*/libserial_arm_core.so*"))
        if not lib:
            raise InstallError("未找到安装后的 libserial_arm_core.so")
        candidate = self.logs / "verify-setup.bash"
        candidate.write_text(self.setup_text())
        # dlopen catches missing runtime dependencies without opening hardware
        python = self.python or Path(sys.executable)
        self.run(
            "verify-core",
            [python, "-c", "import ctypes,sys; ctypes.CDLL(sys.argv[1])", lib[0]],
            source=candidate,
        )
        if self.plan.terminal:
            binary = self.prefix / "bin/serial_arm_terminal"
            if not binary.is_file() or not os.access(binary, os.X_OK):
                raise InstallError(f"未找到 Terminal：{binary}")
            self.run("verify-terminal", [binary, "--help"], source=candidate)
            model_probe = self.prefix / "bin/serial_arm_model_probe"
            if not model_probe.is_file() or not os.access(model_probe, os.X_OK):
                raise InstallError(f"未找到 Model Probe：{model_probe}")
            self.run("verify-model-probe", [model_probe, "--help"], source=candidate)
            model_calibrator = self.prefix / "bin/serial_arm_model_calibrator"
            if not model_calibrator.is_file() or not os.access(
                model_calibrator, os.X_OK
            ):
                raise InstallError(f"未找到 Model Calibrator：{model_calibrator}")
            self.run(
                "verify-model-calibrator",
                [model_calibrator, "--help"],
                source=candidate,
            )
        if self.plan.rl:
            probe = self.prefix / "bin/serial_arm_rl_probe"
            if not probe.is_file() or not os.access(probe, os.X_OK):
                raise InstallError(f"未找到 Robotics Library 离线探针：{probe}")
            self.run("verify-rl", [probe, "--help"], source=candidate)
            if self.plan.robot == "dm_arm":
                self.run("verify-rl-profile", [probe, "--profile", "DM-Arm", "--positions", "0,0,0,0,0,0"],
                         source=candidate)
        if self.plan.ros2:
            ros_candidate = self.logs / "verify-ros-setup.bash"
            ros_candidate.write_text(self.ros_setup_text())
            for package in self.plan.packages:
                self.run(
                    "verify-" + package,
                    ["ros2", "pkg", "prefix", package],
                    source=ros_candidate,
                )
        if self.plan.python:
            self.run(
                "verify-python",
                [self.python, "-c", "import serial_arm; print(serial_arm.__file__)"],
                source=candidate,
            )
            self.run(
                "verify-python-binding",
                [self.python, self.root / "tools/check_python_binding.py"],
                source=candidate,
            )
        if self.plan.robot == "dm_arm":
            for package in ("serial_arm_robot_profiles", "dm_arm_description", "seeed_b601_dm_description"):
                if not (self.prefix / "share" / package).is_dir():
                    raise InstallError(f"缺少机器人资源：{package}")
        return candidate.read_text()

    def commit(self, setup_text):
        if native_inputs(self.root, self.plan.describe()) != self.native_inputs:
            raise InstallError("构建期间源码发生变化，请重新执行安装")
        # Generation-specific setup first, manifest last. A failed manifest write
        # never switches the stable environment entry to an uncommitted generation
        generation = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        setup_path = self.state / "environments" / (generation + ".bash")
        atomic_write(setup_path, setup_text)
        ros_setup_path = self.state / "environments" / (generation + "-ros2.bash")
        atomic_write(ros_setup_path, self.ros_setup_text())
        manifest = self.plan.describe()
        manifest.update(
            schema_version=1,
            status="verified",
            verified_at=datetime.now(timezone.utc).isoformat(),
            installed_components=[
                c
                for c in ("core", "terminal", "python", "ros2", "moveit", "rl")
                if c == "core" or getattr(self.plan, c)
            ],
            gui=False,
            gui_requested=self.plan.gui,
            robot_supports=["dm_arm", "seeed_b601_dm"] if self.plan.robot == "dm_arm" else [],
            ros_setup=str(self.ros_setup) if self.plan.ros2 else None,
            native_library_paths=self.dependency_library_paths(),
            workspace_setup=str(setup_path),
            ros_workspace_setup=str(ros_setup_path) if self.plan.ros2 else None,
            backend_setup=str(self.setup),
            install_prefix=str(self.prefix),
            build_dir=str(self.build),
            log_dir=str(self.logs),
            python_executable=str(self.python) if self.python else None,
        )
        manifest.update(getattr(self, "gui_state", {}))
        defaults = profile_defaults(self.root) if self.plan.robot == "dm_arm" else {}
        check_profile_paths(self.prefix, defaults, ros2=self.plan.ros2)
        manifest["native_receipt"] = {
            **self.native_inputs,
            "profile_defaults": profile_hashes(defaults),
            "installed_sha256": installed_content(self.prefix, defaults),
        }
        # Stable entry loads the setup selected by the committed manifest
        entry = self.state / "setup.bash"
        atomic_write(entry, self.entry_text())
        atomic_write(self.state / "ros2-setup.bash", self.entry_text("ros_workspace_setup"))
        run_entry = self.state / "run"
        atomic_write(
            run_entry,
            """#!/usr/bin/env bash
set -eo pipefail
if [[ $# -eq 0 ]]; then echo 'Usage: ./.install/run COMMAND [ARGS...]' >&2; exit 2; fi
if [[ "$1" == ros2 ]]; then
    source "$(dirname "${BASH_SOURCE[0]}")/ros2-setup.bash"
else
    source "$(dirname "${BASH_SOURCE[0]}")/setup.bash"
fi
exec "$@"
""",
        )
        run_entry.chmod(0o755)
        atomic_write(
            self.state / "manifest.json",
            json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        )

    def refresh_runtime_entries(self, manifest):
        """Upgrade existing installations without rebuilding any native code"""
        if not manifest.get('install_prefix'): return
        original = (self.plan, self.prefix, self.build, self.setup, self.ros_setup, self.python)
        try:
            self.plan = SimpleNamespace(ros2=bool(manifest.get('ros2')), python=bool(manifest.get('python')),
                                        rl=bool(manifest.get('rl')), rl_prefix=manifest.get('rl_prefix', ''))
            self.python = Path(manifest['python_executable']) if manifest.get('python_executable') else None
            self.prefix = Path(manifest['install_prefix'])
            self.build = Path(manifest.get('build_dir') or self.build)
            self.setup = Path(manifest.get('backend_setup') or self.prefix / 'setup.bash')
            self.ros_setup = Path(manifest.get('ros_setup') or '/opt/ros/humble/setup.bash')
            native = self.state / 'native-setup.bash'
            ros = self.state / 'adapter-setup.bash'
            atomic_write(native, self.setup_text())
            atomic_write(ros, self.ros_setup_text())
            manifest.update(workspace_setup=str(native),
                            ros_workspace_setup=str(ros) if self.plan.ros2 else None,
                            native_library_paths=self.dependency_library_paths())
            atomic_write(self.state / 'setup.bash', self.entry_text())
            atomic_write(self.state / 'ros2-setup.bash', self.entry_text('ros_workspace_setup'))
            run = self.state / 'run'
            atomic_write(run, '#!/usr/bin/env bash\nset -eo pipefail\n'
                'if [[ $# -eq 0 ]]; then echo "Usage: ./.install/run COMMAND [ARGS...]" >&2; exit 2; fi\n'
                'if [[ "$1" == ros2 ]]; then source "$(dirname "${BASH_SOURCE[0]}")/ros2-setup.bash"; '
                'else source "$(dirname "${BASH_SOURCE[0]}")/setup.bash"; fi\nexec "$@"\n')
            run.chmod(0o755)
        finally:
            self.plan, self.prefix, self.build, self.setup, self.ros_setup, self.python = original

    def entry_text(self, key="workspace_setup"):
        # Python prints one trusted path; shell quotes it as data, never evals it
        return """#!/usr/bin/env bash
_serial_arm_state_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_serial_arm_setup="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1])).get(sys.argv[2]) or "")' "$_serial_arm_state_dir/manifest.json" "__SETUP_KEY__")" || return
if [[ -z "$_serial_arm_setup" || ! -f "$_serial_arm_setup" ]]; then
    echo '当前安装不包含所需环境，请重新选择安装组件' >&2
    unset _serial_arm_state_dir _serial_arm_setup
    return 1
fi
source "$_serial_arm_setup"
_serial_arm_rc=$?
unset _serial_arm_state_dir _serial_arm_setup
return "$_serial_arm_rc"
""".replace("__SETUP_KEY__", key)


def install(plan):
    runner = Runner(plan)
    runner.state.mkdir(parents=True, exist_ok=True)
    with (runner.state / "install.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("另一个安装进程正在执行，请等待其结束", file=sys.stderr)
            return 3
        attempt = {
            "preset": plan.preset,
            "started_at": datetime.now(timezone.utc).isoformat(),
            "status": "running",
            "log_dir": str(runner.logs),
        }
        atomic_write(runner.state / "last_attempt.json", json.dumps(attempt, indent=2))
        try:
            runner.preflight()
            if plan.gui_only:
                from gui import install_gui

                runner.gui_state = install_gui(runner)
                manifest_file = runner.state / "manifest.json"
                manifest = (
                    json.loads(manifest_file.read_text())
                    if manifest_file.exists()
                    else {
                        "schema_version": 1,
                        "status": "gui_ready",
                        "installed_components": [],
                        "workspace_setup": str(runner.state / "gui-setup.bash"),
                    }
                )
                manifest.pop("tests", None)
                manifest["installed_components"] = [component for component in manifest.get("installed_components", []) if component != "tests"]
                if not manifest_file.exists():
                    atomic_write(
                        runner.state / "gui-setup.bash", "#!/usr/bin/env bash\n:\n"
                    )
                    atomic_write(runner.state / "setup.bash", runner.entry_text())
                manifest.update(runner.gui_state)
                runner.refresh_runtime_entries(manifest)
                atomic_write(
                    manifest_file,
                    json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
                )
            else:
                runner.native_inputs = native_inputs(runner.root, plan.describe())
                with preserve_profiles(runner):
                    runner.clean_configuration()
                    if plan.ros2:
                        runner.ros()
                    else:
                        runner.native()
                if plan.rl:
                    runner.robotics_library()
                setup_text = runner.verify()
                if plan.gui:
                    from gui import install_gui

                    runner.gui_state = install_gui(runner)
                runner.commit(setup_text)
            attempt["status"] = "succeeded"
        except (
            InstallError,
            OSError,
            subprocess.SubprocessError,
            KeyboardInterrupt,
        ) as error:
            attempt.update(status="failed", stage=runner.stage, error=str(error))
            print(
                f"安装未完成：{error}\n修复以上问题后重新运行同一命令", file=sys.stderr
            )
            return 130 if isinstance(error, KeyboardInterrupt) else 1
        finally:
            atomic_write(
                runner.state / "last_attempt.json",
                json.dumps(attempt, ensure_ascii=False, indent=2),
            )
    if plan.gui_only:
        print("GUI 安装与检查完成")
    else:
        print(
            "安装与离线检查完成；\n环境入口：source "
            + shlex.quote(str(runner.state / "setup.bash"))
        )
    if plan.terminal and not plan.gui_only:
        command = "serial_arm_terminal"
        print(
            "Terminal：./.install/run "
            + command
            + (" --robot-profile DM-Arm" if plan.robot == "dm_arm" else " --help")
        )
    if plan.rl:
        print("Robotics Library：./.install/run serial_arm_rl_probe --help")
    if plan.gui:
        print("图形工作台：./launch.sh")
    return 0
