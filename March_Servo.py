from __future__ import annotations

import threading
import time
from pathlib import Path
import sys
from flask import Flask, render_template, request, jsonify
from Servo import Servo, SERVO_PIN

try:
    import yaml
except ImportError:
    yaml = None 

try:
    import odrive
    from odrive.enums import AxisState, ControlMode, InputMode
    from odrive.utils import dump_errors
except ImportError:
    print("错误: ODrive 库未安装。请运行 'pip install odrive' 进行安装。")
    sys.exit(1)

try:
    from Imu import ImuParser
except ImportError:
    print("错误：无法导入本地模块 Imu.ImuParser。请确保 Imu.py 在同一目录下。")
    sys.exit(1)


DEFAULT_CONFIG = {
    'serial_port': '/dev/ttyUSB0',
    'baud': 115200,
    'flywheel_axis_index': 1,
    'drivewheel_axis_index': 0,
    'kp': 7.0,
    'ki': 3.0,
    'kd': 0.5,
    'max_torque': 20.0,
    'target_pitch': 2.015,
    'imu_timeout': 1.0,
    'safety_angle': 45.0,
    'control_hz': 50,
    'velocity': 1.0,
    'odrive_timeout': 10.0,
}


def load_config(path: str | Path) -> dict:
    """从 YAML 文件加载配置，如果文件不存在则使用默认配置。"""
    p = Path(path)
    if not p.exists():
        print("警告: 未找到 config.yaml 文件，将使用默认配置。")
        return DEFAULT_CONFIG.copy()
    if yaml is None:
        raise RuntimeError('PyYAML 未安装，无法加载配置文件。请运行 "pip install pyyaml"。')
    
    with p.open('r', encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
        
    cfg = DEFAULT_CONFIG.copy()
    cfg.update(data)
    return cfg


class MarchCtrl:
    """
    ODrive 自平衡与驱动控制类。
    - 连接到 ODrive 并控制两个轴：飞轮用于平衡，驱动轮用于移动。
    - 从 IMU 读取姿态数据。
    - 运行 PID 控制器以保持平衡。
    - 通过 Flask Web 服务器接收指令来控制驱动轮。
    """
    def __init__(self, config: dict):
        # 从配置字典中解包参数
        self.port = config['serial_port']
        self.baud = config['baud']
        self.flywheel_axis_index = config['flywheel_axis_index']
        self.drivewheel_axis_index = config['drivewheel_axis_index']
        self.march_velocity = config['velocity']
        self.odrive_timeout = config['odrive_timeout']
        
        self.parser = ImuParser()

        # PID
        self.kp = config['kp']
        self.ki = config['ki']
        self.kd = config['kd']
        self.integral = 0.0
        self.last_error = 0.0

        self.max_torque = float(config['max_torque'])
        self.friction_torque = config.get('friction_torque', 0.0)

        # 舵机
        self.servo = Servo(SERVO_PIN)
        self.servo_middle = config.get('servo_middle', 0.0)
        self.servo_max_range = config.get('servo_max_range', 20.0)
        self.servo.set_angle(self.servo_middle)

        # 运行时
        self.stop_event = threading.Event()
        self._imu_thread: threading.Thread | None = None
        self._ctrl_thread: threading.Thread | None = None

        self.startup_angle_margin = config.get('startup_angle_margin', 1.0)
        self.startup_angle_speed = config.get('startup_angle_speed', 5.0)

        # ODrive 对象
        self.odrive = None
        self.flywheel_axis = None
        self.drive_axis = None

        # IMU
        self.last_eul = (0.0, 0.0, 0.0)
        self.last_update = 0.0

        # 控制参数
        self.target_pitch = float(config['target_pitch'])
        self.imu_timeout = float(config['imu_timeout'])
        self.safety_angle = float(config['safety_angle'])
        self.loop_dt = 1.0 / float(config['control_hz']) if config.get('control_hz', 50) > 0 else 0.02

    def connect_odrive(self):
        """查找、连接并配置 ODrive 的两个轴。"""
        print("正在查找 ODrive...")
        try:
            self.odrive = odrive.find_any(timeout=self.odrive_timeout)
            print(f"成功找到 ODrive, 固件版本: {self.odrive.fw_version_major}.{self.odrive.fw_version_minor}.{self.odrive.fw_version_revision}")
            dump_errors(self.odrive, clear=True)
        except Exception as e:
            raise RuntimeError(f"连接 ODrive 失败: {e}")

        # 配置飞轮轴
        self.flywheel_axis = getattr(self.odrive, f"axis{self.flywheel_axis_index}")
        print(f"正在配置飞轮轴 (axis{self.flywheel_axis_index})...")
        self._calibrate_and_configure_axis(self.flywheel_axis, ControlMode.TORQUE_CONTROL, InputMode.PASSTHROUGH)

        # 配置文件驱动轴
        self.drive_axis = getattr(self.odrive, f"axis{self.drivewheel_axis_index}")
        print(f"正在配置驱动轮轴 (axis{self.drivewheel_axis_index})...")
        self._calibrate_and_configure_axis(self.drive_axis, ControlMode.VELOCITY_CONTROL, InputMode.VEL_RAMP)
        
        print("ODrive 双轴配置完成。")

    def _calibrate_and_configure_axis(self, axis, control_mode, input_mode=None):
        """校准并配置单个 ODrive 轴。"""
        if not axis.motor.is_calibrated or not axis.encoder.is_ready:
            print(f"正在校准 axis...")
            axis.requested_state = AxisState.FULL_CALIBRATION_SEQUENCE
            
            time.sleep(20)
        
        if not axis.motor.is_calibrated or not axis.encoder.is_ready:
            raise RuntimeError(f"axis 校准未成功完成。")

        axis.requested_state = AxisState.CLOSED_LOOP_CONTROL
        time.sleep(0.5)
        axis.controller.config.control_mode = control_mode
        if input_mode:
            axis.controller.config.input_mode = input_mode
        time.sleep(0.5)
        print(f"当前电机已进入闭环控制模式。")

    def start(self):
        """启动 IMU 读取和主控制循环。"""
        self._imu_thread = threading.Thread(target=self._imu_read_loop, daemon=True)
        self._ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._imu_thread.start()
        self._ctrl_thread.start()
        print("IMU 和控制线程已启动。")

    def stop(self):
        """停止所有电机并关闭程序。"""
        self.stop_event.set()
        print("正在停止电机...")
        try:
            if self.flywheel_axis:
                self.flywheel_axis.requested_state = AxisState.IDLE
                self.flywheel_axis.controller.input_torque = 0.0
            if self.drive_axis:
                self.drive_axis.requested_state = AxisState.IDLE
                self.drive_axis.controller.input_vel = 0.0
        except Exception as e:
            print(f"停止电机时出错: {e}")
        print("程序已安全停止。")

    def _imu_read_loop(self):
        """在后台线程中持续从串口读取和解析 IMU 数据。"""
        import serial
        try:
            ser = serial.Serial(self.port, baudrate=self.baud, timeout=0.5)
        except Exception as e:
            print(f"打开串口失败 {self.port}@{self.baud}: {e}")
            self.stop_event.set()
            return

        print(f"串口已打开: {self.port} @ {self.baud}, 开始解析 IMU 数据")
        while not self.stop_event.is_set():
            try:
                data = ser.read(ser.in_waiting or 1)
                for b in data:
                    self.parser.feed(b)
                eul = tuple(self.parser.eul)
                if eul != self.last_eul:
                    self.last_eul = eul
                    self.last_update = time.time()
                time.sleep(0.002)
            except Exception as e:
                print(f"IMU 读取线程异常: {e}")
                self.stop_event.set()
                break
        ser.close()

    def _pid(self, target: float, measured: float, dt: float) -> float:
        """PID 控制器实现。"""
        error = target - measured
        self.integral += error * dt
        derivative = (error - self.last_error) / dt if dt > 0 else 0.0
        out = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.last_error = error
        return out

    def _control_loop(self):
        """主控制循环，负责平衡和响应指令。"""
        last_time = 0.0

        print("等待车辆满足启动条件...")
        while not self.stop_event.is_set():
            row = float(self.last_eul[1])
            angle_speed = float(self.parser.gyr[1])
            
            angle_ok = abs(row - self.target_pitch) <= self.startup_angle_margin
            speed_ok = abs(angle_speed) <= self.startup_angle_speed

            if angle_ok and speed_ok:
                print("\n条件满足，开始平衡控制!")
                last_time = time.time()
                break
            
            print(f"等待中... 角度: {row:>6.2f}° (目标: {self.target_pitch:.2f}°), 角速度: {angle_speed:>6.2f}°/s", end='\r')
            time.sleep(0.1)

        while not self.stop_event.is_set():
            t0 = time.time()
            dt = t0 - last_time if last_time > 0 else self.loop_dt
            last_time = t0

            if time.time() - self.last_update > self.imu_timeout:
                if self.flywheel_axis:
                    self.flywheel_axis.controller.input_torque = 0.0
                print("等待 IMU 数据...", end='\r')
                time.sleep(0.05)
                continue

            row = float(self.last_eul[1])
            if abs(row) > self.safety_angle:
                print(f"角度过大 ({row:.1f}°), 已停止电机输出", end='\r')
                servo_angle = self.servo_middle
                time.sleep(0.5)
                continue
            
            # 平衡控制
            servo_angle = self._pid(self.target_pitch, row, dt)
            
            servo_angle = max(self.servo_middle - self.servo_max_range, min(self.servo_middle + self.servo_max_range, servo_angle))

            try:
                self.flywheel_axis.controller.input_torque = float(servo_angle)
                print(f"角度={row:>6.3f}°, 舵机转角={servo_angle:>4.2f} Nm, 驱动速度={self.drive_axis.controller.input_vel:.2f} t/s", end='\r')
            except Exception as e:
                print(f"写入电机扭矩失败: {e}")

            time.sleep(max(0.0, self.loop_dt - (time.time() - t0)))

    def set_forward(self):
        if self.drive_axis: self.drive_axis.controller.input_vel =  self.march_velocity
    
    def set_backward(self):
        if self.drive_axis: self.drive_axis.controller.input_vel = - self.march_velocity

    def set_stop(self):
        if self.drive_axis: self.drive_axis.controller.input_vel = 0.0

# --- Flask Web 服务器 ---
app = Flask(__name__)
ctrl: MarchCtrl | None = None

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/move', methods=['POST'])
def move():
    if not ctrl:
        return jsonify(status="error", message="控制器未初始化"), 500
    
    action = request.json.get('action')
    if action == 'forward':
        ctrl.set_forward()
    elif action == 'backward' :
        ctrl.set_backward()
    elif action == 'stop':
        ctrl.set_stop()
    else:
        # 忽略其他动作，因为此脚本只关心移动
        pass
        
    return jsonify(status="ok")

def main():
    """主函数，加载配置，启动控制器和 Flask 服务器。"""
    global ctrl
    cfg_path = Path(__file__).parent / 'config.yaml'
    
    try:
        cfg = load_config(cfg_path)
        ctrl = MarchCtrl(config=cfg)
        
        ctrl.connect_odrive()
        
        print("按回车键启动平衡和Web控制...")
        input()
        
        ctrl.start()
        
        print("Web 服务器正在 http://0.0.0.0:5000 上运行")
        # 在单独的线程中运行 Flask 服务器，以避免阻塞主线程
        flask_thread = threading.Thread(target=lambda: app.run(host='0.0.0.0', port=5000), daemon=True)
        flask_thread.start()

        # 保持主线程活动，直到接收到退出信号
        while not ctrl.stop_event.is_set():
            time.sleep(1)

    except (RuntimeError, KeyboardInterrupt) as e:
        if isinstance(e, RuntimeError):
            print(f"程序启动失败: {e}")
        else:
            print("\n检测到 Ctrl+C，正在停止...")
    finally:
        if ctrl:
            ctrl.stop()
        print("程序已退出。")


if __name__ == '__main__':
    main()