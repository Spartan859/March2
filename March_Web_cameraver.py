from __future__ import annotations

import argparse
import threading
import time
import Socket_m
from typing import Optional
from flask import Flask, render_template, request, jsonify
from Servo import Servo, SERVO_PIN
import os
import yaml
import camera_utils
import cv2
import numpy as np

PERSON_SAFETY_DISTANCE_M = 1.5
OBSTACLE_SAFETY_DISTANCE_M = 1.0

try:
    from Imu import ImuParser
except Exception:
    print("错误：无法导入本地模块 read_imu.ImuParser")
    raise


class BalanceCtrl:
    def __init__(self,
                 serial_port: str = 'COM12',
                 baud: int = 115200,
                 axis_drive_index: int = 0,
                 axis_flywheel_index: int = 1,
                 # 角度环 (外环)
                 angle_kp: float = -7.6,
                 angle_ki: float = 0.0,
                 angle_kd: float = -1.4,
                 # 角速度环 (中环)
                 angle_v_kp: float = 1.4,
                 angle_v_ki: float = 0.0,
                 angle_v_kd: float = 1.1,
                 angle_target_base: float = -1.6,  # 新增：可配置基准角
                 # 飞轮零速校正环 (最外慢环)
                 flywheel_speed_kp: float = -1.2,
                 flywheel_speed_ki: float = -0.6,
                 flywheel_speed_kd: float = 0.0,
                 max_torque: float = 5.0,
                 roll_diff_limit: float = 0.03,
                 socket_ip: str = '192.168.251.55',
                 socket_ports: list[int] | None = None,
                 march_velocity: float = 5.0,
                 person_safety_distance: float = 1.5,
                 obstacle_safety_distance: float = 1.0,
                 visualize: bool = False):
        self.port = serial_port
        self.baud = baud
        self.axis_drive_index = axis_drive_index
        self.axis_flywheel_index = axis_flywheel_index
        self.parser = ImuParser()
        self.aiCamera = camera_utils.CameraAI(visualize=visualize)
        self.person_safety_distance = person_safety_distance
        self.obstacle_safety_distance = obstacle_safety_distance
        self.movement_state = "Stopped" # 新增：用于可视化
        self.safety_status_message = "System Ready" # 新增：用于在可视化窗口显示详细状态

        self.roll_diff_limit = roll_diff_limit  # 如果两次读取的 roll 差值过大, 则忽略此次读取 
        self._first_imu_received = 0

        # --- PID 参数 ---
        # 角度环 (Angle Loop)
        self.angle_kp = angle_kp
        self.angle_ki = angle_ki
        self.angle_kd = angle_kd
        self.angle_integral = 0.0
        self.angle_target_base = float(angle_target_base)  # 对应 task.c 中的 param.angular_zero

        # 角速度环 (Angular Velocity Loop)
        self.angle_v_kp = angle_v_kp
        self.angle_v_ki = angle_v_ki
        self.angle_v_kd = angle_v_kd
        self.angle_v_integral = 0.0
        self.angle_v_last_error = 0.0

        # 飞轮零速校正环 (Flywheel Zero Speed Loop)
        self.flywheel_speed_kp = flywheel_speed_kp
        self.flywheel_speed_ki = flywheel_speed_ki
        self.flywheel_speed_integral = 0.0
        
        self.max_torque = float(max_torque) # 此参数可用于配置ODrive的扭矩/电流限制
        self.flywheel_speed_limit = max_torque # 对应 task.c 中的 fly_wheel_rate_limit

        # 新增：Socket 配置
        self.socket_ip = socket_ip
        self.socket_ports = socket_ports if socket_ports is not None else []

        # runtime
        self.stop_event = threading.Event()
        self._imu_thread: Optional[threading.Thread] = None
        self._ctrl_thread: Optional[threading.Thread] = None

        # ODrive objects (optional)
        self.odrive = None
        self.axis_flywheel = None
        self.axis_drive = None
        self.march_velocity = march_velocity
        self.simulate = False
        self.servo = Servo(SERVO_PIN)
        self.servo.set_angle(-10)  # 初始位置

        # IMU receive bookkeeping
        self.last_eul = (0.0, 0.0, 0.0)
        self.last_acc = (0.0, 0.0, 0.0)
        self.last_gyr = (0.0, 0.0, 0.0)
        self.last_update = 0.0

    def connect_odrive(self, timeout: float = 10.0):
        try:
            import odrive
            from odrive.utils import dump_errors
            from odrive.enums import AxisState, AxisError, ControlMode
        except Exception:
            print("未检测到 odrive 库或无法导入, 进入模拟模式（不会向电机发送命令）")
            self.simulate = True
            return

        print("查找 ODrive...")
        try:
            od = odrive.find_any(timeout=timeout)
            self.odrive = od
            self.axis_flywheel = getattr(od, f"axis{self.axis_flywheel_index}")
            self.axis_drive = getattr(od, f"axis{self.axis_drive_index}")
            print(f"找到 ODrive, 固件: {od.fw_version_major}.{od.fw_version_minor}.{od.fw_version_revision}")
            # 清除旧错误
            try:
                dump_errors(od, clear=True)
            except Exception:
                pass

            # 如果未校准, 尝试校准（会等待一段时间）
            if not self.axis_flywheel.motor.is_calibrated or not self.axis_flywheel.encoder.is_ready:
                print("飞轮电机校准中...")
                from odrive.enums import AxisState
                self.axis_flywheel.requested_state = AxisState.FULL_CALIBRATION_SEQUENCE
                # 等待校准完成或超时
                t0 = time.time()
                while time.time() - t0 < 18.0:
                    if self.axis_flywheel.error != 0:
                        print(f"轴校准失败, 错误: {self.axis_flywheel.error}")
                        break
                    if getattr(self.axis_flywheel, 'current_state', None) == AxisState.IDLE and self.axis_flywheel.encoder.is_ready:
                        break
                    time.sleep(0.5)
            
            if not self.axis_drive.motor.is_calibrated or not self.axis_drive.encoder.is_ready:
                print("后轮电机校准中...")
                from odrive.enums import AxisState
                self.axis_drive.requested_state = AxisState.FULL_CALIBRATION_SEQUENCE
                # 等待校准完成或超时
                t0 = time.time()
                while time.time() - t0 < 18.0:
                    if self.axis_drive.error != 0:
                        print(f"轴校准失败, 错误: {self.axis_drive.error}")
                        break
                    if getattr(self.axis_drive, 'current_state', None) == AxisState.IDLE and self.axis_drive.encoder.is_ready:
                        break
                    time.sleep(0.5)

            # 进入闭环控制并设置为速度控制模式
            try:
                from odrive.enums import AxisState, ControlMode
                self.axis_flywheel.requested_state = AxisState.CLOSED_LOOP_CONTROL
                self.axis_drive.requested_state = AxisState.CLOSED_LOOP_CONTROL
                time.sleep(0.5)
                self.axis_flywheel.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
                self.axis_drive.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
                time.sleep(0.5)
            except Exception:
                pass

            print("ODrive 连接并尝试进入闭环控制（若硬件可用）。")
        except Exception as e:
            print(f"无法连接 ODrive: {e}\n进入模拟模式")
            self.simulate = True

    def start(self):
        # 启动串口读取线程（ImuParser 直接在同一进程中解析, 我们只需定期从串口读取字节）
        self._imu_thread = threading.Thread(target=self._imu_read_loop, daemon=True)
        self._ctrl_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._imu_thread.start()
        self._ctrl_thread.start()
        if not self.aiCamera.start():
            print("\nFailed to start CameraAI service. Please check camera connection and logs.")
            # 根据需要决定是否在这里退出
        else:
            print("\nCameraAI service is running. Starting main application loop...")
            print(f"Safety protocol: STOP if a person is detected within {self.person_safety_distance} meters or any obstacle within {self.obstacle_safety_distance} meters.")
        print("Press Ctrl+C to exit.")

    def stop(self):
        self.stop_event.set()
        self.aiCamera.stop()  # 确保停止CameraAI服务
        # 解除扭矩, 并把轴设为空闲（若有硬件）
        try:
            if not self.simulate and self.axis_flywheel is not None and self.axis_drive is not None:
                self.axis_flywheel.controller.input_vel = 0.0
                self.axis_drive.controller.input_vel = 0.0
                from odrive.enums import AxisState
                self.axis_flywheel.requested_state = AxisState.IDLE
                self.axis_drive.requested_state = AxisState.IDLE
        except Exception:
            pass

    def _imu_read_loop(self):
        import serial
        try:
            ser = serial.Serial(self.port, baudrate=self.baud, timeout=0.5)
        except Exception as e:
            print(f"打开串口失败 {self.port}@{self.baud}: {e}")
            self.stop_event.set()
            return

        print(f"串口已打开: {self.port} @ {self.baud}, 开始解码 IMU 数据")
        try:
            while not self.stop_event.is_set():
                data = ser.read(ser.in_waiting or 1)
                for b in data:
                    self.parser.feed(b)
                eul = tuple(self.parser.eul)
                # if self._first_imu_received < 1:
                #     print(f"IMU 数据变化: {self.last_eul[1]:.2f} -> {eul[1]:.2f}", end = '', flush = True)
                #     self.last_eul = eul
                #     self._first_imu_received += 1
                #     print("\n计数器：", self._first_imu_received,'\n')
                # elif abs(eul[1] - self.last_eul[1]) > self.roll_diff_limit:
                #     # 如果两次读取的 roll 差值过大, 则忽略此次读取 (可能是抖动或错误数据)
                #     print(f"忽略异常 roll 变化: {self.last_eul[1]:.2f} -> {eul[1]:.2f}", end = '', flush = True)
                #     self._first_imu_received = 0
                #     continue
                # else:
                #     self.last_eul = eul
                self.last_eul = eul
                self.last_gyr = tuple(self.parser.gyr) # 同时获取陀螺仪数据
                self.last_update = time.time()
                time.sleep(0.01)
        except Exception as e:
            print(f"IMU 读取线程异常: {e}")
        finally:
            try:
                ser.close()
            except Exception:
                pass
            self.stop_event.set()

    def _angle_pid(self, current_angle: float, target_angle: float, current_gyro: float) -> float:
        """角度环PID，对应 task.c 的 X_balance_Control"""
        error = current_angle - target_angle
        self.angle_integral += error
        # 积分限幅
        self.angle_integral = max(-30.0, min(30.0, self.angle_integral))
        # C代码中的 `(gyro)*param.angular_kd` 实际上是P-D控制中的D项作用在测量值上，以避免目标值突变带来的冲击
        output = self.angle_kp * error + self.angle_ki * self.angle_integral + self.angle_kd * current_gyro
        return output

    def _angular_velocity_pid(self, current_gyro: float, target_gyro: float) -> float:
        """角速度环PID，对应 task.c 的 Angle_Velocity - 改为离散型"""
        error = current_gyro - target_gyro
        self.angle_v_integral += error  # 不乘dt，与C代码一致
        # 积分限幅
        self.angle_v_integral = max(-10000.0, min(10000.0, self.angle_v_integral))
        
        derivative = error - self.angle_v_last_error  # 不除dt，与C代码一致
        
        output = self.angle_v_kp * error + self.angle_v_ki * self.angle_v_integral + self.angle_v_kd * derivative
        self.angle_v_last_error = error
        return output

    def _flywheel_zero_speed_pid(self, current_speed: float) -> float:
        """飞轮零速校正环，对应 task.c 的 Velocity_Control"""
        target_speed = 0.0
        error = current_speed - target_speed
        self.flywheel_speed_integral += error
        # 积分限幅
        self.flywheel_speed_integral = max(-200.0, min(200.0, self.flywheel_speed_integral))
        
        # 注意 task.c 中对 kp 和 ki 的缩放
        output = error * (self.flywheel_speed_kp / 10.0) + self.flywheel_speed_integral * (self.flywheel_speed_ki / 1000.0)
        return output

    def _control_loop(self):
        last_time = time.time()
        
        # 用于模拟 task.c 中的多速率控制
        loop_counter = 0
        pwm_accel = 0.0 # 飞轮速度校正量
        pwm_x = 0.0     # 目标角速度

        # 主控制循环，模拟 task.c 中 2ms 的定时器中断，这里用 500Hz
        loop_interval = 0.002 # 2ms
        
        while not self.stop_event.is_set():
            t_start = time.time()
            loop_counter += 1

            if loop_counter >= 30000:
                loop_counter = 0

            # if IMU hasn't updated recently, don't command torque
            if time.time() - self.last_update > 1.0:
                if not self.simulate and self.axis_flywheel is not None:
                    try:
                        self.axis_flywheel.controller.input_vel = 0.0
                    except Exception: pass
                print("等待 IMU 数据...")
                time.sleep(0.05)
                continue

            # 从IMU获取数据
            roll_angle = float(self.last_eul[1]) # 对应 imu.rol
            roll_gyro = float(self.last_gyr[0])  # 对应 imu.vx (通常是x轴)

            # --- 模拟 task.c 的多速率控制 ---
            
            # 1. 飞轮零速校正环 (最外慢环, 对应 cnt1>=80, 80*2ms = 160ms)
            if loop_counter % 80 == 0:
                current_flywheel_speed = 0.0
                if not self.simulate and self.axis_flywheel is not None:
                    try:
                        current_flywheel_speed = self.axis_flywheel.encoder.vel_estimate
                    except Exception: pass
                pwm_accel = self._flywheel_zero_speed_pid(current_flywheel_speed)
            
            #pwm_accel=0.0

            # 2. 角度环 (中速环, 对应 cnt>=15, 15*2ms = 30ms)
            if loop_counter % 15 == 0:
                # 目标角度 = 基础目标角度 + 飞轮速度校正量
                dynamic_target_angle = self.angle_target_base + pwm_accel
                pwm_x = self._angle_pid(roll_angle, dynamic_target_angle, roll_gyro)

            # 3. 角速度环 (最内快环, 每次循环都执行)
            final_flywheel_speed = self._angular_velocity_pid(roll_gyro, pwm_x)
            # 限制飞轮速度
            final_flywheel_speed = max(-self.flywheel_speed_limit, min(self.flywheel_speed_limit, final_flywheel_speed))

            # 安全检查：角度过大则停止
            if abs(roll_angle - self.angle_target_base) > 15.0:
                print(f"角度过大 ({roll_angle:.1f}°), 已停止电机输出", end='\r')
                final_flywheel_speed = 0.0
                # 重置积分项
                self.angle_integral = 0.0
                self.angle_v_integral = 0.0
                self.flywheel_speed_integral = 0.0

            # 发送指令给 ODrive
            if self.simulate or self.axis_flywheel is None:
                print(f"roll={roll_angle:.2f}, target_vel={final_flywheel_speed:.2f} (模拟)")
                send_speed = final_flywheel_speed
            else:
                try:
                    self.axis_flywheel.controller.input_vel = float(final_flywheel_speed)
                    actual_speed = 0.0
                    try:
                        actual_speed = self.axis_flywheel.encoder.vel_estimate
                    except Exception:
                        pass
                    send_speed = actual_speed
                    print(f"roll={roll_angle:>6.2f}°, target_vel={final_flywheel_speed:>5.2f} turns/s", end='\r')
                except Exception as e:
                    send_speed = final_flywheel_speed
                    print(f"写入速度失败: {e}")

            # 新增：发送横滚角 & 飞轮速度
            if self.socket_ports:
                try:
                    if len(self.socket_ports) > 0:
                        Socket_m.send_param(self.socket_ip, self.socket_ports[0], roll_angle)
                    if len(self.socket_ports) > 1:
                        Socket_m.send_param(self.socket_ip, self.socket_ports[1], send_speed)
                except Exception as e:
                    print(f"\nSocket 发送失败: {e}")

            # 保持循环频率
            t_elapsed = time.time() - t_start
            time.sleep(max(0, loop_interval - t_elapsed))

    def set_forward(self):
        if self.axis_drive: self.axis_drive.controller.input_vel =  self.march_velocity
        self.movement_state = "Forward"
    
    def set_backward(self):
        if self.axis_drive: self.axis_drive.controller.input_vel = - self.march_velocity
        self.movement_state = "Backward"

    def set_stop(self):
        if self.axis_drive: self.axis_drive.controller.input_vel = 0.0
        self.movement_state = "Stopped"

app = Flask(__name__)
ctrl: BalanceCtrl | None = None

@app.route('/')
def index():
    return render_template('index.html')

@app.route('/move', methods=['POST'])
def move():
    if not ctrl:
        return jsonify(status="error", message="控制器未初始化"), 500
    
    action = request.json.get('action')
    
    if action == 'forward':
        is_path_safe, reason = ctrl.aiCamera.is_safe(
            person_safe_dist=ctrl.person_safety_distance, 
            obstacle_safe_dist=ctrl.obstacle_safety_distance
        )
        ctrl.safety_status_message = reason # 无论如何都更新状态
        if is_path_safe:
            ctrl.set_forward()
            ctrl.safety_status_message = "Moving Forward" # 明确前进状态
            return jsonify(status="ok", message="Moving forward")
        else:
            ctrl.set_stop()
            print(f"指令被拒绝: {reason}") # 终端反馈依然保留
            return jsonify(status="blocked", message=reason)
    elif action == 'backward' :
        ctrl.set_backward()
        ctrl.safety_status_message = "Moving Backward"
    elif action == 'stop':
        ctrl.set_stop()
        ctrl.safety_status_message = "Stopped by User"
    else:
        # 忽略其他动作，因为此脚本只关心移动
        pass
        
    return jsonify(status="ok")

def _visualization_loop(controller: BalanceCtrl):
    """在一个单独的线程中运行可视化窗口，以避免阻塞主循环。"""
    print("可视化线程已启动。在窗口激活时按 'q' 键退出。")
    while not controller.stop_event.is_set():
        frame, heatmap, detections = controller.aiCamera.get_latest_visuals_and_detections()
        
        if frame is None:
            # 优化：增加等待时间，确保能等到较慢的检测线程生成第一帧
            time.sleep(0.5)
            continue

        display_frame = frame.copy()
        
        # 绘制检测框和距离
        if detections:
            for person in detections:
                box = person.get('box')
                dist = person.get('distance_m', 0.0)
                if not box: continue
                
                x, y, w, h = box
                is_close = 0.01 < dist < controller.person_safety_distance
                color = (0, 0, 255) if is_close else (0, 255, 0)
                
                cv2.rectangle(display_frame, (x, y), (x + w, y + h), color, 2)
                label = f"{dist:.2f}m"
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(display_frame, (x, y - 20), (x + tw, y), color, -1)
                cv2.putText(display_frame, label, (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)

        # 在左上角显示详细的安全状态
        status_text = controller.safety_status_message
        # 根据状态内容决定颜色（红色警告，绿色正常）
        color = (0, 0, 255) if status_text.startswith('停止') else (0, 255, 0)
        (tw, th), _ = cv2.getTextSize(status_text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        cv2.rectangle(display_frame, (5, 5), (15 + tw, 25 + th), (0, 0, 0), -1)
        cv2.putText(display_frame, status_text, (10, 15 + th), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        
        # 优化：如果 heatmap 不存在，则只显示主画面
        if heatmap is None:
            cv2.imshow('Real-time Detection', display_frame)
        else:
            # 合并图像并显示
            combined_display = np.hstack((display_frame, heatmap))
            cv2.imshow('Real-time Detection', combined_display)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("在可视化窗口中按下了 'q'，正在停止...")
            controller.stop()
            break
        
        time.sleep(0.03) # ~30 FPS

def main():
    global ctrl

    parser = argparse.ArgumentParser(description="Balance Controller with Web Interface and Visualization")
    parser.add_argument('--visualize', action='store_true', help="Enable real-time visualization of camera detections.")
    args = parser.parse_args()

    # 与原 argparse 默认值一致的默认配置
    default_cfg = {
        "port": "/dev/ttyUSB0",
        "baud": 115200,
        "axis": 1,
        "angle_kp": 350.0,
        "angle_ki": 0.0,
        "angle_kd": 0.7,
        "angle_v_kp": 0.5,
        "angle_v_ki": 0.0,
        "angle_v_kd": 0.1,
        "flywheel_speed_kp": 0.1,
        "flywheel_speed_ki": 0.45,
        "angle_target_base": -1.81,
        "socket_ip": "192.168.220.153",
        "socket_ports": [12344, 12346],
        "max_torque": 20.0,
        "roll_diff_limit": 0.1,
        "march_velocity": 1.0,
        "person_safety_distance": 1.5,
        "obstacle_safety_distance": 0.5,
    }

    # 读取 config.yaml（不存在则生成一份默认配置）
    cfg_path = os.path.join(os.path.dirname(__file__), "config.yaml")
    if not os.path.exists(cfg_path):
        print(f"未找到 {cfg_path}，已用默认参数生成该文件。")
        with open(cfg_path, "w", encoding="utf-8") as f:
            yaml.safe_dump(default_cfg, f, allow_unicode=True, sort_keys=False)
        cfg = default_cfg
    else:
        with open(cfg_path, "r", encoding="utf-8") as f:
            loaded = yaml.safe_load(f) or {}
        # 用默认值填充缺失项
        cfg = {**default_cfg, **loaded}

    ctrl = BalanceCtrl(serial_port=cfg["port"], baud=cfg["baud"],
                       axis_flywheel_index=cfg["axis"],
                       angle_kp=cfg["angle_kp"], angle_ki=cfg["angle_ki"], angle_kd=cfg["angle_kd"],
                       angle_v_kp=cfg["angle_v_kp"], angle_v_ki=cfg["angle_v_ki"], angle_v_kd=cfg["angle_v_kd"],
                       flywheel_speed_kp=cfg["flywheel_speed_kp"], flywheel_speed_ki=cfg["flywheel_speed_ki"],
                       max_torque=cfg["max_torque"],
                       socket_ip=cfg["socket_ip"], socket_ports=cfg["socket_ports"],
                       angle_target_base=cfg["angle_target_base"], roll_diff_limit=cfg["roll_diff_limit"],
                       march_velocity=cfg["march_velocity"],
                       person_safety_distance=cfg["person_safety_distance"],
                       obstacle_safety_distance=cfg["obstacle_safety_distance"],
                       visualize=args.visualize)
    ctrl.connect_odrive()

    try:
        print("按回车开始控制（Ctrl+C 急停）...")
        input()
        ctrl.start()

        print("Web 服务器正在 http://0.0.0.0:5000 上运行")
        # 在单独的线程中运行 Flask 服务器，以避免阻塞主线程
        flask_thread = threading.Thread(target=lambda: app.run(host='0.0.0.0', port=5000), daemon=True)
        flask_thread.start()

        # 如果需要，启动可视化线程
        if args.visualize:
            vis_thread = threading.Thread(target=_visualization_loop, args=(ctrl,), daemon=True)
            vis_thread.start()

        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("检测到 Ctrl+C, 停止...")
    finally:
        ctrl.stop()
        if args.visualize:
            cv2.destroyAllWindows()

if __name__ == '__main__':
    main()