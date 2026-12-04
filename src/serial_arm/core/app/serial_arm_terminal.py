#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
SerialArm pybind11 Python 交互终端

使用流程
--------
1 创建虚拟环境并安装 Python 构建依赖

    python3 -m venv .venv
    source .venv/bin/activate
    python -m pip install --upgrade pip
    python -m pip install numpy scikit-build-core build

2 Pinocchio 位于 /opt/openrobots 时加载环境

    export PATH=/opt/openrobots/bin:$PATH
    export CMAKE_PREFIX_PATH=/opt/openrobots:$CMAKE_PREFIX_PATH
    export LD_LIBRARY_PATH=/opt/openrobots/lib:$LD_LIBRARY_PATH
    export PKG_CONFIG_PATH=/opt/openrobots/lib/pkgconfig:$PKG_CONFIG_PATH

3 使用 scikit-build-core 调用 CMake 编译 pybind11 扩展并生成 wheel

    cd python
    python -m build --wheel

    python -m pip install --force-reinstall dist/serial_arm-*.whl
    cd ..

4 验证 wheel 是否正确安装

    python -c "import serial_arm; print(serial_arm.__file__)"
    python -c "import serial_arm; print('serial_arm import OK')"

输出路径应位于当前 .venv 的 site-packages 中，而不是仓库源码目录

5 先做无真机检查

    python serial_arm_terminal.py \
        --robot-profile DM-Arm \
        --check-only

6 启动交互终端

    python serial_arm_terminal.py \
        --robot-profile DM-Arm

也可以不使用 Robot Profile，显式传入路径

    python serial_arm_terminal.py \
        --config /path/to/robot.yaml \
        --hardware-plugin /path/to/backend.so \
        --hardware-config /path/to/hardware.yaml

依赖
----
Python >= 3.10
NumPy >= 1.24
pybind11 由 SerialArm-Core 源码仓库内置，无需额外安装
scikit-build-core >= 0.10
build
python3-dev
CMake
C++17 编译器
yaml-cpp
Pinocchio

构建 wheel 时必须启用

    SERIAL_ARM_BUILD_PYTHON=ON

需要通过 Python 控制真机时，还必须构建并安装对应 Hardware Backend

安全说明
--------
runtime.write_enabled=true 时使用指定 Hardware Backend；false 时使用离线 mock 后端

模型前馈模式应在 INACTIVE 状态设置

RobotSession.stop() 直接停止 C++ worker 并调用底层 deactivate，不执行停放轨迹

“使能 / 失能 / 故障”子菜单中的显式停放先执行

    move_to(park_pos)
    → 等待实测位置与速度判据
    → hold_current()
    → stop()

退出终端要求先完成失能；自动退出停放策略由桌面宿主按已验收计划执行

通信中断或 FAULT 时，软件不能保证所有关节仍有保持力矩；
应先使用机械支撑，再决定是否强制失能
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path
from typing import Any, Callable, Optional

import numpy as np

DEFAULT_CONFIG = "config/arm.yaml"


def enum_name(value: Any) -> str:
    name = getattr(value, "name", None)
    if isinstance(name, str):
        return name
    return str(value).rsplit(".", 1)[-1]


def vector(value: Any) -> np.ndarray:
    return np.ascontiguousarray(np.asarray(value, dtype=np.float64).reshape(-1))


def print_vector(name: str, value: Any) -> None:
    values = vector(value)
    text = ", ".join(f"{item:.6f}" for item in values)
    print(f"{name:<24} [{text}]")


def print_matrix(name: str, value: Any) -> None:
    data = np.asarray(value, dtype=np.float64)
    print(f"{name} {data.shape}:")
    print(np.array2string(data, precision=6, suppress_small=False))


def read_int(prompt: str) -> Optional[int]:
    try:
        return int(input(prompt).strip())
    except EOFError:
        return None
    except ValueError:
        return -1


def read_float(prompt: str) -> Optional[float]:
    try:
        value = float(input(prompt).strip())
    except EOFError:
        return None
    except ValueError:
        return math.nan
    return value if math.isfinite(value) else math.nan


def read_vector(prompt: str, size: int) -> Optional[np.ndarray]:
    try:
        parts = input(prompt).strip().split()
    except EOFError:
        return None
    if len(parts) != size:
        return np.array([], dtype=np.float64)
    try:
        values = np.asarray([float(item) for item in parts], dtype=np.float64)
    except ValueError:
        return np.array([], dtype=np.float64)
    if not np.all(np.isfinite(values)):
        return np.array([], dtype=np.float64)
    return np.ascontiguousarray(values)


class Terminal:
    def __init__(
        self,
        serial_arm_module: Any,
        config: Path,
        hardware_plugin: str,
        hardware_config: Path,
        serial_port: Optional[str] = None,
        baudrate: Optional[int] = None,
        bus: Optional[str] = None,
    ) -> None:
        self.serial_arm_module = serial_arm_module
        self.config_path = config
        self.hardware_plugin = hardware_plugin
        self.hardware_overrides = {
            "serial_port": serial_port,
            "baudrate": baudrate,
            "bus": bus,
        }
        self.cfg = serial_arm_module.load_robot_cfg(
            str(config),
            hardware_plugin,
            str(hardware_config),
            serial_port=serial_port,
            baudrate=baudrate,
            bus=bus,
        )
        self.session = serial_arm_module.RobotSession(
            config,
            hardware_plugin,
            hardware_config,
            serial_port=serial_port,
            baudrate=baudrate,
            bus=bus,
        )
        self.joint_names = list(self.cfg.joint_names)
        self.dynamics = serial_arm_module.Dynamics()
        self.dynamics.configure(self.cfg.dynamics)
        self.quit = False

    def banner(self) -> None:
        print("\n==============================================")
        print(" SerialArm Python Binding Terminal")
        print(
            f" backend: {self.hardware_plugin if self.cfg.runtime.write_enabled else 'offline'}"
        )
        print(f" config : {self.config_path}")
        for name, value in self.hardware_overrides.items():
            if value is not None:
                print(f" {name:<7}: {value} (override)")
        print("==============================================")
        if self.cfg.runtime.write_enabled:
            print(
                "[危险] 当前终端使用真机运行前必须确认机械臂已支撑、零位、方向、限位和电机型号正确"
            )
        else:
            print(
                "[离线] runtime.write_enabled=false，不连接串口、不使能电机、不写入真实硬件"
            )
        print("[说明] 实时循环由 C++ RobotSession worker 维护")

    def menu(self) -> None:
        print("\n------------ 主菜单 ------------")
        print(" 1. 状态查看")
        print(" 2. 使能 / 失能 / 故障")
        print(" 3. 控制方式与执行增益")
        print(" 4. 运动与命令")
        print(" 5. 动力学与配置")
        print(" 6. 工具与监视")
        print(" 0. 退出终端（需先失能）")

    def run(self) -> int:
        self.banner()
        handlers: dict[int, Callable[[], Any]] = {
            0: self.safe_exit,
            1: self.status_menu,
            2: self.power_fault_menu,
            3: self.mode_menu,
            4: self.motion_menu,
            5: self.dynamics_menu,
            6: self.tools_menu,
        }

        while not self.quit:
            self.menu()
            try:
                choice = read_int("请选择: ")
                if choice is None:
                    if not self.safe_exit():
                        print("输入已断开，未完成正常退出；仅执行底层资源清理，不启动停放轨迹")
                        return 1
                    continue
                handler = handlers.get(choice)
                if handler is None:
                    print("未知菜单编号")
                    continue
                handler()
            except KeyboardInterrupt:
                print("\n收到 KeyboardInterrupt，退出前需先失能")
                self.safe_exit()
            except self.serial_arm_module.SerialArmError as error:
                print(f"serial_arm 调用失败: {error}")
            except Exception as error:
                print(f"Python 终端异常: {type(error).__name__}: {error}")
        return 0

    def run_submenu(
        self, title: str, items: list[tuple[int, str, Callable[[], Any]]]
    ) -> None:
        print(f"\n------------ {title} ------------")
        for number, label, _ in items:
            print(f"{number:2d}. {label}")
        print(" 0. 返回主菜单")
        choice = read_int("请选择: ")
        if choice is None or choice == 0:
            return
        for number, _, handler in items:
            if choice == number:
                handler()
                return
        print("未知菜单编号")

    def status_menu(self) -> None:
        self.run_submenu(
            "状态查看",
            [
                (1, "查看 RobotSession 状态", self.summary),
                (2, "查看 Joint / Actuator 周期状态", self.show_states),
                (3, "查看执行器静态参数", self.show_actuators),
                (4, "查看配置摘要", self.show_config),
            ],
        )

    def power_fault_menu(self) -> None:
        self.run_submenu(
            "使能 / 失能 / 故障",
            [
                (1, "start() / activate()", self.start),
                (2, "回到停放姿态并 stop()", self.park_and_stop),
                (3, "立即 stop() 并失能（危险）", self.force_stop),
                (4, "clear_fault()", self.clear_fault),
                (5, "FAULT 进入受限拖拽恢复", self.enter_fault_drag_recovery),
                (6, "FAULT 返回刚性保持", self.return_to_fault_rigid_hold),
                (7, "查看当前故障恢复模式", self.show_fault_hold_mode),
            ],
        )

    def mode_menu(self) -> None:
        self.control_context()
        self.run_submenu(
            "控制方式与执行增益",
            [
                (1, "选择控制方式（失能后切换）", self.set_control_path),
                (2, "选择增益用途 / 进入拖拽", self.set_impedance),
                (3, "当前位置保持", self.hold),
                (4, "选择模型前馈（失能后切换）", self.set_model_mode),
                (5, "设置重力补偿比例", self.set_gravity_scale),
            ],
        )

    def motion_menu(self) -> None:
        self.run_submenu(
            "运动与命令",
            [
                (1, "梯形参考移动到绝对位置", self.move_absolute),
                (2, "梯形参考执行相对移动", self.move_relative),
                (3, "停止移动并保持当前位置", self.hold),
            ],
        )

    def dynamics_menu(self) -> None:
        self.run_submenu(
            "动力学与配置",
            [
                (1, "查看动力学向量与末端位姿", self.show_dynamics),
                (2, "查看质量矩阵与末端 Jacobian", self.show_matrices),
                (3, "读取指定 Frame 位姿与 Jacobian", self.show_frame),
                (4, "查看配置摘要", self.show_config),
            ],
        )

    def tools_menu(self) -> None:
        self.run_submenu(
            "工具与监视",
            [
                (1, "执行 pybinding 只读自检", self.self_check),
                (2, "连续监视状态", self.monitor),
            ],
        )

    def start(self) -> None:
        if self.session.running:
            print("RobotSession 已经运行")
            return
        self.session.start()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            snapshot = self.session.snapshot
            if snapshot.valid:
                print("start() 成功，C++ worker 已获得合法周期快照")
                return
            if snapshot.last_error:
                print(f"后台错误: {snapshot.last_error}")
                return
            time.sleep(0.02)
        print("start() 已返回，但尚未获得合法周期快照")

    def park_and_stop(self) -> bool:
        actual_cfg = self.session.config
        path = actual_cfg.runtime.control_path
        parking = actual_cfg.shutdown.for_path(path)
        if not parking.enabled:
            print("当前执行路径未允许停放再失能")
            return False
        if self.session.state == self.serial_arm_module.RobotState.INACTIVE:
            print("Robot 已经处于 INACTIVE")
            return True
        if not self.session.running:
            print("控制线程未运行，不能执行停放轨迹")
            return False
        if self.session.state == self.serial_arm_module.RobotState.FAULT:
            print("Robot 处于 FAULT，不能执行正常停放轨迹")
            return False
        target = vector(parking.park_pos)
        position_tolerance = vector(parking.position_tolerance)
        velocity_tolerance = vector(parking.velocity_tolerance)
        n = len(self.joint_names)
        if any(len(value) != n for value in (target, position_tolerance, velocity_tolerance)):
            print("请先设置完整的停放目标和逐关节到位容差")
            return False
        rigid_phase = parking.strategy == self.serial_arm_module.ParkingStrategy.RIGID
        if not rigid_phase and path == self.serial_arm_module.ControlPath.CSP:
            validation = actual_cfg.capability.admittance.validation
            if not validation.observation_validated or not validation.response_validated:
                print("CSP 柔性停放需要先完成外力和响应验收")
                return False
        requested_mode = (self.serial_arm_module.JointImpedanceMode.RIGID if rigid_phase
                          else self.serial_arm_module.JointImpedanceMode.COMPLIANT)
        print("开始回到配置的停放姿态")
        print_vector("park_pos", target)
        self.session.set_impedance_mode(requested_mode)
        mode_pending = True
        motion_id = None
        started = time.monotonic()
        last_report = started
        last_sequence = None
        settled: Optional[float] = None
        completed = False
        while self.session.running:
            now = time.monotonic()
            if now - started > float(parking.timeout_s):
                self.session.hold_current()
                print("停放超时，已取消停车并请求当前位置保持，取消 stop()")
                return False
            snapshot = self.session.snapshot
            if self.session.state != self.serial_arm_module.RobotState.ACTIVE:
                print("停放被中断，机械臂已离开 ACTIVE")
                return False
            if snapshot.last_error:
                print(f"停放过程中后台错误: {snapshot.last_error}")
                return False
            if not snapshot.valid or snapshot.sequence == last_sequence:
                time.sleep(0.02)
                continue
            last_sequence = snapshot.sequence
            if mode_pending:
                if snapshot.cycle.interaction_mode == requested_mode:
                    mode_pending = False
                    if motion_id is None:
                        motion_id = self.session.move_to(target, float(parking.speed_scale))
                    settled = None
                time.sleep(0.02)
                continue
            pos_error = np.abs(vector(snapshot.cycle.joint_state.pos) - target)
            vel = np.abs(vector(snapshot.cycle.joint_state.vel))
            if not np.all(np.isfinite(pos_error)) or not np.all(np.isfinite(vel)):
                self.session.hold_current()
                print("停放反馈含无效数值，取消 stop()")
                return False
            position_ratio = pos_error / position_tolerance
            velocity_ratio = vel / velocity_tolerance
            reference_complete = snapshot.motion.id == motion_id and snapshot.motion.reference_complete
            # Same dimensionless following boundary as Core park_policy.hpp
            position_boundary = 1.0 if rigid_phase else 2.0
            reached = bool(reference_complete and np.all(position_ratio <= position_boundary)
                           and np.all(velocity_ratio <= 1))
            if reached:
                if settled is None:
                    settled = now
                if now - settled >= float(parking.settle_time_s):
                    if rigid_phase:
                        completed = True
                        break
                    requested_mode = self.serial_arm_module.JointImpedanceMode.RIGID
                    self.session.set_impedance_mode(requested_mode)
                    rigid_phase = True
                    mode_pending = True
                    settled = None
                    print("柔性参考到位且实测接近并稳定，交接刚性，重新检查严格到位判据")
            else:
                settled = None
            if now - last_report >= 1.0:
                pi, vi = int(np.argmax(position_ratio)), int(np.argmax(velocity_ratio))
                print(f"[停放] 最差位置容差比例={position_ratio[pi]:.3f} ({self.joint_names[pi]})，"
                      f"最差速度容差比例={velocity_ratio[vi]:.3f} ({self.joint_names[vi]})")
                last_report = now
            time.sleep(0.02)
        if not completed or self.session.state != self.serial_arm_module.RobotState.ACTIVE:
            print("停放被中断，未确认到位，取消 stop()")
            return False
        self.session.stop()
        if self.session.state != self.serial_arm_module.RobotState.INACTIVE:
            print("停放后未确认失能")
            return False
        print("已到达停放姿态并 stop()")
        return True

    def safe_exit(self) -> bool:
        if self.session.state != self.serial_arm_module.RobotState.INACTIVE:
            print("请先显式停放并失能，或在可靠支撑下立即失能，再退出终端")
            return False
        self.quit = True
        print("Python 终端退出")
        return True

    def force_stop(self) -> None:
        if not self.session.running:
            print("RobotSession 已经停止")
            return
        if input("机械臂可能立即下落；确认已支撑后输入 FORCE: ").strip() != "FORCE":
            print("已取消")
            return
        self.session.stop()
        print("已立即 stop() 并失能")

    def clear_fault(self) -> None:
        self.session.clear_fault()
        print(f"clear_fault() 完成，state={enum_name(self.session.state)}")

    def enter_fault_drag_recovery(self) -> None:
        self.session.enter_fault_drag_recovery()
        print("已进入 FAULT 受限拖拽恢复")

    def return_to_fault_rigid_hold(self) -> None:
        self.session.return_to_fault_rigid_hold()
        print("已返回 FAULT 刚性保持")

    def show_fault_hold_mode(self) -> None:
        print(f"FaultHoldMode           : {enum_name(self.session.fault_hold_mode)}")

    def set_impedance(self) -> None:
        arm = self.serial_arm_module
        print("\n1 刚性\n2 柔性\n3 拖拽\n4 伺服跟踪")
        modes = {1: arm.JointImpedanceMode.RIGID, 2: arm.JointImpedanceMode.COMPLIANT,
                 3: arm.JointImpedanceMode.DRAG, 4: arm.JointImpedanceMode.SERVO_TRACKING}
        mode = modes.get(read_int("交互模式: "))
        if mode is None:
            print("交互模式输入无效")
            return
        self.session.set_impedance_mode(mode)
        print(f"已选择交互模式 {enum_name(mode)}")

    def control_context(self) -> None:
        cfg = self.session.config
        snapshot = self.session.snapshot
        mode = enum_name(snapshot.cycle.interaction_mode) if snapshot.valid else "—"
        print(f"执行路径: {enum_name(cfg.runtime.control_path)} | 交互模式: {mode}")

    def set_control_path(self) -> None:
        print("\n1 MIT\n2 CSP")
        choices = {1: self.serial_arm_module.ControlPath.MIT, 2: self.serial_arm_module.ControlPath.CSP}
        path = choices.get(read_int("执行路径: "))
        if path is None:
            print("执行路径输入无效")
            return
        self.session.set_control_path(path)
        self.cfg = self.session.config
        self.control_context()

    def set_model_mode(self) -> None:
        print("\n1 NONE\n2 GRAVITY\n3 FULL_INVERSE_DYNAMICS")
        modes = {
            1: self.serial_arm_module.ModelFeedforwardMode.NONE,
            2: self.serial_arm_module.ModelFeedforwardMode.GRAVITY,
            3: self.serial_arm_module.ModelFeedforwardMode.FULL_INVERSE_DYNAMICS,
        }
        mode = modes.get(read_int("模式: "))
        if mode is None:
            print("模式输入无效")
            return
        self.session.set_model_feedforward_mode(mode)
        print(f"模型前馈模式已切换为 {enum_name(mode)}")

    def move_absolute(self) -> None:
        target = read_vector(
            f"输入 {len(self.joint_names)} 个目标位置 rad: ", len(self.joint_names)
        )
        speed = read_float("速度比例 (0, 1]: ")
        if target is None or target.size != len(self.joint_names):
            print("目标输入无效")
            return
        if speed is None or not math.isfinite(speed) or speed <= 0.0 or speed > 1.0:
            print("速度比例无效")
            return
        self.session.move_to(target, speed)
        print("绝对目标已提交")

    def move_relative(self) -> None:
        snapshot = self.session.snapshot
        if not snapshot.valid:
            print("请先 start() 并等待合法周期快照")
            return
        delta = read_vector(
            f"输入 {len(self.joint_names)} 个相对位移 rad: ", len(self.joint_names)
        )
        speed = read_float("速度比例 (0, 1]: ")
        if delta is None or delta.size != len(self.joint_names):
            print("相对位移输入无效")
            return
        if speed is None or not math.isfinite(speed) or speed <= 0.0 or speed > 1.0:
            print("速度比例无效")
            return
        target = vector(snapshot.cycle.joint_state.pos) + delta
        self.session.move_to(target, speed)
        print_vector("relative target", target)

    def hold(self) -> None:
        self.session.hold_current()
        print("已停止移动并请求保持当前位置")

    def summary(self) -> None:
        snapshot = self.session.snapshot
        print(f"RobotState             : {enum_name(self.session.state)}")
        self.control_context()
        print(f"FaultHoldMode          : {enum_name(self.session.fault_hold_mode)}")
        print(f"configured             : {self.session.configured}")
        print(f"running                : {self.session.running}")
        print(f"snapshot.valid         : {snapshot.valid}")
        print(f"snapshot.last_error    : {snapshot.last_error or '<empty>'}")
        if snapshot.valid:
            print(f"cycle dt               : {snapshot.cycle.dt:.9f} s")
            print_vector("joint position", snapshot.cycle.joint_state.pos)

    def show_states(self) -> None:
        snapshot = self.session.snapshot
        if not snapshot.valid:
            print("尚无合法周期快照")
            return
        cycle = snapshot.cycle
        pos = vector(cycle.joint_state.pos)
        vel = vector(cycle.joint_state.vel)
        acc = vector(cycle.joint_acc)
        tor = vector(cycle.joint_state.tor)

        print("\nJoint feedback:")
        print(f"{'joint':<10}{'pos':<13}{'vel':<13}{'acc':<13}{'tor':<13}")
        for i, name in enumerate(self.joint_names):
            print(
                f"{name:<10}{pos[i]:<13.6f}{vel[i]:<13.6f}{acc[i]:<13.6f}{tor[i]:<13.6f}"
            )

        cmd = cycle.joint_cmd
        print("\nJoint command:")
        fields = [
            vector(cmd.pos),
            vector(cmd.vel),
            vector(cycle.joint_ref_acc),
            vector(cmd.tor),
            vector(cycle.model_feedforward),
            vector(cmd.kp),
            vector(cmd.kd),
        ]
        print(
            f"{'joint':<10}{'pos':<12}{'vel':<12}{'ref_acc':<12}{'tor':<12}{'model_ff':<12}{'kp':<10}{'kd':<10}"
        )
        for i, name in enumerate(self.joint_names):
            print(
                f"{name:<10}{fields[0][i]:<12.6f}{fields[1][i]:<12.6f}{fields[2][i]:<12.6f}"
                f"{fields[3][i]:<12.6f}{fields[4][i]:<12.6f}{fields[5][i]:<10.6f}{fields[6][i]:<10.6f}"
            )

        state = cycle.actuator_state
        act_cmd = cycle.actuator_cmd
        info = list(self.session.actuator_info)
        arrays = [
            vector(state.pos),
            vector(state.vel),
            vector(state.tor),
            np.asarray(state.online).reshape(-1),
            np.asarray(state.enabled).reshape(-1),
            np.asarray(state.err_code).reshape(-1),
            vector(act_cmd.pos),
            vector(act_cmd.vel),
            vector(act_cmd.tor),
            vector(act_cmd.kp),
            vector(act_cmd.kd),
        ]
        print("\nActuator feedback and backend command:")
        print(
            f"{'actuator':<12}{'idx':<6}{'pos':<11}{'vel':<11}{'tor':<11}{'on':<5}{'en':<5}{'err':<6}"
            f"{'cmd_pos':<11}{'cmd_vel':<11}{'cmd_tor':<11}{'kp':<9}{'kd':<9}"
        )
        for i, item in enumerate(info):
            print(
                f"{item.name:<12}{i:<6}{arrays[0][i]:<11.5f}{arrays[1][i]:<11.5f}{arrays[2][i]:<11.5f}"
                f"{int(arrays[3][i]):<5}{int(arrays[4][i]):<5}{int(arrays[5][i]):<6}"
                f"{arrays[6][i]:<11.5f}{arrays[7][i]:<11.5f}{arrays[8][i]:<11.5f}"
                f"{arrays[9][i]:<9.5f}{arrays[10][i]:<9.5f}"
            )
        print(f"cycle dt: {cycle.dt:.9f} s")

    def show_dynamics(self) -> None:
        snapshot = self.session.snapshot
        if not snapshot.valid:
            print("尚无合法动力学快照")
            return
        info = self.session.dynamics_info
        state = snapshot.dynamics
        print(
            f"joints_count={info.joints_count}, nq={info.nq}, nv={info.nv}, total_mass={info.total_mass:.6f} kg"
        )
        for name, value in [
            ("q", state.pos),
            ("dq", state.vel),
            ("ddq_est", state.acc),
            ("tau_feedback", state.tor),
            ("ddq_ref", state.ref_acc),
            ("gravity", state.gravity),
            ("gravity_compensation", state.gravity_compensation),
            ("nonlinear", state.nonlinear),
            ("coriolis", state.coriolis),
            ("inverse_dynamics", state.inverse_dynamics),
            ("forward_dynamics", state.forward_dynamics),
        ]:
            print_vector(name, value)
        print_matrix("tool_pose", state.tool_pose)

    def show_matrices(self) -> None:
        snapshot = self.session.snapshot
        if not snapshot.valid:
            print("尚无合法动力学快照")
            return
        print_matrix("mass_matrix", snapshot.dynamics.mass_matrix)
        print_matrix("tool_jacobian", snapshot.dynamics.tool_jacobian)

    def show_actuators(self) -> None:
        print(
            f"{'actuator':<12}{'joint':<10}{'min_pos':<11}{'max_pos':<11}{'max_vel':<11}{'max_eff':<11}{'max_kp':<10}{'max_kd':<10}"
        )
        for item in self.session.actuator_info:
            print(
                f"{item.name:<12}{item.joint_name:<10}{item.min_pos:<11.5f}{item.max_pos:<11.5f}"
                f"{item.max_vel:<11.5f}{item.max_effort:<11.5f}{item.max_kp:<10.5f}{item.max_kd:<10.5f}"
            )
        print_vector("pos_ratio", self.cfg.mapper.pos_ratio)
        print_vector("tor_ratio", self.cfg.mapper.tor_ratio)
        print_vector("direction", self.cfg.mapper.direction)
        print_vector("joint_zero_offset", self.cfg.mapper.joint_zero_offset)
        print_vector("actuator_zero_offset", self.cfg.mapper.actuator_zero_offset)

    def set_gravity_scale(self) -> None:
        values = read_vector(
            f"输入 {len(self.joint_names)} 个比例 [0, 2]（1.0=URDF 原模型，>1.0=补偿模型低估）: ", len(self.joint_names)
        )
        if (
            values is None
            or values.size != len(self.joint_names)
            or np.any(values < 0.0)
            or np.any(values > 2.0)
        ):
            print("输入无效")
            return
        self.session.set_gravity_scale(values)
        self.cfg.dynamics.gravity_scale = values
        print("gravity_scale 已提交；不会回写 YAML")

    def show_config(self) -> None:
        cfg = self.session.config
        print(f"ctrl_frequency_hz       : {cfg.runtime.ctrl_frequency_hz}")
        print(f"write_enabled           : {cfg.runtime.write_enabled}")
        print(
            f"model_feedforward_mode  : {enum_name(cfg.runtime.model_feedforward_mode)}"
        )
        print(f"control_path            : {enum_name(cfg.runtime.control_path)}")
        parking = self.session.config.shutdown.for_path(self.session.config.runtime.control_path)
        print(f"parking_enabled        : {parking.enabled}")
        print(f"parking_strategy       : {enum_name(parking.strategy)}")
        print_vector("park_pos", parking.park_pos)
        print(f"park_speed_scale        : {parking.speed_scale}")
        print_vector("park_position_tolerance", parking.position_tolerance)
        print_vector("park_velocity_tolerance", parking.velocity_tolerance)
        print(f"park_settle_time_s      : {parking.settle_time_s}")
        print(f"park_timeout_s          : {parking.timeout_s}")
        print(f"cmd_timeout_s           : {cfg.safety.cmd_timeout_s}")
        print(f"state_timeout_s         : {cfg.safety.state_timeout_s}")
        print(f"max_dt_s                : {cfg.safety.max_dt_s}")
        print(f"urdf_path               : {cfg.dynamics.urdf_path}")
        print(f"base_frame              : {cfg.dynamics.base_frame}")
        print(f"tool_frame              : {cfg.dynamics.tool_frame}")
        print_vector("gravity_scale", cfg.dynamics.gravity_scale)
        print_vector("min_pos", cfg.safety.limits.min_pos)
        print_vector("max_pos", cfg.safety.limits.max_pos)
        print_vector("max_vel", cfg.safety.limits.max_vel)
        print_vector("max_acc", cfg.safety.limits.max_acc)
        print_vector("max_effort", cfg.safety.limits.max_effort)

    def refresh_offline_dynamics(self) -> bool:
        snapshot = self.session.snapshot
        if not snapshot.valid:
            print("尚无合法周期快照")
            return False
        cycle = snapshot.cycle
        self.dynamics.update(
            vector(cycle.joint_state.pos),
            vector(cycle.joint_state.vel),
            vector(cycle.joint_acc),
            vector(cycle.joint_state.tor),
            vector(cycle.joint_ref_acc),
        )
        return True

    def show_frame(self) -> None:
        name = input("输入 Frame 名称: ").strip()
        if not name or not self.refresh_offline_dynamics():
            return
        print_matrix(f"{name} pose", self.dynamics.frame_pose(name))
        print_matrix(f"{name} Jacobian", self.dynamics.frame_jacobian(name))

    def self_check(self) -> None:
        required = [
            "RobotSession",
            "Dynamics",
            "JointCtrller",
            "JointActuatorMapper",
            "Safety",
            "load_robot_cfg",
            "RobotState",
            "JointImpedanceMode",
            "ModelFeedforwardMode",
        ]
        missing = [
            name for name in required if not hasattr(self.serial_arm_module, name)
        ]
        if missing:
            print("缺少公开符号: " + ", ".join(missing))
            return

        zero = np.zeros(len(self.joint_names), dtype=np.float64)
        dynamics = self.serial_arm_module.Dynamics()
        dynamics.configure(self.cfg.dynamics)
        dynamics.update(zero, zero, zero, zero, zero)
        checks = {
            "gravity": np.asarray(dynamics.gravity).shape == (len(self.joint_names),),
            "mass_matrix": np.asarray(dynamics.mass_matrix).shape
            == (len(self.joint_names), len(self.joint_names)),
            "tool_pose": np.asarray(dynamics.tool_pose).shape == (4, 4),
            "tool_jacobian": np.asarray(dynamics.tool_jacobian).shape
            == (6, len(self.joint_names)),
        }
        print(f"RobotSession configured : {self.session.configured}")
        print(f"Actuator count          : {len(self.session.actuator_info)}")
        for name, passed in checks.items():
            print(f"{name:<24}: {'PASS' if passed else 'FAIL'}")
        print("该检查只验证绑定和离线 Dynamics，不代表真机已经验证")

    def monitor(self) -> None:
        duration = read_float("监视时长 s，0 表示直到 Ctrl+C: ")
        hz = read_float("显示频率 Hz: ")
        if duration is None or hz is None or duration < 0.0 or hz <= 0.0 or hz > 50.0:
            print("参数无效")
            return
        started = time.monotonic()
        try:
            while duration == 0.0 or time.monotonic() - started < duration:
                snapshot = self.session.snapshot
                if snapshot.valid:
                    print(
                        f"state={enum_name(snapshot.robot_state):<10} dt={snapshot.cycle.dt:.6f} "
                        f"q={vector(snapshot.cycle.joint_state.pos)}"
                    )
                else:
                    print(
                        f"state={enum_name(snapshot.robot_state):<10} error={snapshot.last_error or '<empty>'}"
                    )
                time.sleep(1.0 / hz)
        except KeyboardInterrupt:
            print("\n停止监视")


def import_serial_arm() -> Any:
    try:
        import serial_arm
    except ModuleNotFoundError as error:
        raise RuntimeError(
            "无法导入 serial_arm；请先构建并安装 python/dist/serial_arm-*.whl"
        ) from error
    return serial_arm


def check_only(
    serial_arm_module: Any,
    config: Path,
    hardware_plugin: str,
    hardware_config: Path,
    serial_port: Optional[str] = None,
    baudrate: Optional[int] = None,
    bus: Optional[str] = None,
) -> int:
    cfg = serial_arm_module.load_robot_cfg(
        str(config),
        hardware_plugin,
        str(hardware_config),
        serial_port=serial_port,
        baudrate=baudrate,
        bus=bus,
    )
    dynamics = serial_arm_module.Dynamics()
    dynamics.configure(cfg.dynamics)
    zero = np.zeros(len(cfg.joint_names), dtype=np.float64)
    dynamics.update(zero, zero, zero, zero, zero)
    print(f"joint_names          : {list(cfg.joint_names)}")
    print(f"gravity shape        : {np.asarray(dynamics.gravity).shape}")
    print(f"mass_matrix shape    : {np.asarray(dynamics.mass_matrix).shape}")
    print(f"tool_pose shape      : {np.asarray(dynamics.tool_pose).shape}")
    print(f"tool_jacobian shape  : {np.asarray(dynamics.tool_jacobian).shape}")
    print("check-only 完成；没有连接或写入真实硬件")
    return 0


def positive_int(value: str) -> int:
    try:
        result = int(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError(f"Invalid baudrate: {value}") from error
    if result <= 0:
        raise argparse.ArgumentTypeError(f"Invalid baudrate: {value}")
    return result


def non_empty(value: str) -> str:
    if not value:
        raise argparse.ArgumentTypeError("empty value is not allowed")
    return value


def main() -> int:
    parser = argparse.ArgumentParser(description="SerialArm pybind11 Python terminal")
    parser.add_argument("--config", default=DEFAULT_CONFIG)
    parser.add_argument("--hardware-plugin")
    parser.add_argument("--hardware-config")
    parser.add_argument("--robot-profile")
    parser.add_argument("--chain", type=non_empty, default=None, help="Control chain ID in the Profile")
    parser.add_argument("--profile-file", default="")
    parser.add_argument("--serial-port", type=non_empty)
    parser.add_argument("--baudrate", type=positive_int)
    parser.add_argument("--bus", type=non_empty)
    parser.add_argument("--check-only", action="store_true")
    args = parser.parse_args()
    if args.chain and not args.robot_profile:
        parser.error("--chain 需要与 --robot-profile 一起使用")

    try:
        serial_arm_module = import_serial_arm()
        if args.robot_profile:
            if args.config != DEFAULT_CONFIG or args.hardware_plugin or args.hardware_config:
                print(
                    "--robot-profile 不能与 --config/--hardware-plugin/--hardware-config 同时使用",
                    file=sys.stderr,
                )
                return 2
            profile = serial_arm_module.load_robot_profile_core(
                args.robot_profile, args.profile_file, chain=args.chain or ""
            )
            config = Path(profile.core_config_path)
            hardware_plugin = profile.hardware_plugin
            hardware_config = Path(profile.hardware_config_path)
        else:
            if not args.hardware_plugin or not args.hardware_config:
                print(
                    "必须使用 --robot-profile，或同时提供 --config/--hardware-plugin/--hardware-config",
                    file=sys.stderr,
                )
                return 2
            config = Path(args.config).expanduser().resolve()
            hardware_plugin = args.hardware_plugin
            hardware_config = Path(args.hardware_config).expanduser().resolve()

        if not config.is_file():
            print(f"配置文件不存在: {config}", file=sys.stderr)
            return 2
        if not hardware_config.is_file():
            print(f"硬件配置文件不存在: {hardware_config}", file=sys.stderr)
            return 2

        if args.check_only:
            return check_only(
                serial_arm_module,
                config,
                hardware_plugin,
                hardware_config,
                serial_port=args.serial_port,
                baudrate=args.baudrate,
                bus=args.bus,
            )
        return Terminal(
            serial_arm_module,
            config,
            hardware_plugin,
            hardware_config,
            serial_port=args.serial_port,
            baudrate=args.baudrate,
            bus=args.bus,
        ).run()
    except Exception as error:
        print(f"启动失败: {type(error).__name__}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
