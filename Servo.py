#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import threading
import time
import sys

try:
    # 在 Orange Pi 上，Python的wiringpi库通常是 WiringOP 的一个封装
    import wiringpi as pi
    from wiringpi import GPIO
except ImportError:
    print("错误: 无法导入 wiringpi (WiringOP-Python)。请先安装相应库。")
    sys.exit(1)

# --- Orange Pi 配置参数 ---

# !! 重要 !!: 
# 你必须在这里填入通过 `gpio readall` 命令查到的、你的板子上支持硬件PWM的引脚的 wPi 编号。
# 下面的 `1` 只是一个示例值！
SERVO_PIN = 19  # <--- 在此修改为你的PWM引脚的 wPi 编号

# PWM 参数计算 (基于 150MHz 时钟，目标 50Hz)
# 150,000,000 / 50Hz = 3,000,000
PWM_RANGE = 3000000

# 舵机脉冲宽度对应的PWM值 (基于上面的参数计算)
MIN_PWM_VALUE = 75000  # 对应 0.5ms 脉宽
MAX_PWM_VALUE = 375000  # 对应 2.5ms 脉宽
MIN_ANGLE = -90
MAX_ANGLE = 90

class Servo:
    """
    一个使用 WiringOP 和硬件PWM来控制舵机的类，针对 Orange Pi 优化。
    此版本使用后台线程来实现非阻塞的平滑移动。
    """
    def __init__(self, pin, servo_center_deg=-5):
        self.pin = pin
        self.servo_center_deg = servo_center_deg
        self._current_angle = 0.0
        
        # --- 新增：线程控制相关 ---
        self._move_thread = None      # <--- 2. 用于存放移动线程的变量
        self._stop_move = threading.Event() # <--- 3. 用于通知线程停止的"事件"标志

        # Orange Pi 上通常需要使用 wiringPiSetupSys() 或其他特定初始化
        # 我们先尝试标准的 wiringPiSetup()
        if pi.wiringPiSetup() == -1:
            raise RuntimeError("错误: WiringPi 初始化失败。请检查权限(尝试sudo运行)。")

        # --- 初始化硬件PWM ---
        pi.pinMode(self.pin, GPIO.PWM_OUTPUT)
        pi.pwmSetRange(self.pin, PWM_RANGE)
        
        print(f"舵机控制器已在 Orange Pi wPi Pin {self.pin} 上通过硬件PWM初始化。")
        print(f"时钟: 150MHz, PWM频率: 50Hz, 分辨率: {PWM_RANGE}, 脉宽值范围: {MIN_PWM_VALUE}-{MAX_PWM_VALUE}")

    def _angle_to_pwm_value(self, angle):
        """核心：将角度 (-90 ~ 90) 线性映射到PWM写入值"""
        angle = self._clamp(angle, MIN_ANGLE, MAX_ANGLE)
        angle_range = MAX_ANGLE - MIN_ANGLE
        pwm_range = MAX_PWM_VALUE - MIN_PWM_VALUE
        pwm_value = MIN_PWM_VALUE + (angle - MIN_ANGLE) * pwm_range / angle_range
        return int(pwm_value)

    def _clamp(self, val, lo, hi):
        """限制一个值的范围"""
        return max(lo, min(hi, val))

    @property
    def current_angle(self):
        """获取当前舵机角度"""
        return self._current_angle

    def set_angle(self, angle, stop_previous_move=True, update_current_angle=True):
        """
        直接设置舵机到目标角度。
        重要: 这个操作会立即停止任何正在进行的平滑移动。
        """
        # <--- 4. 在直接设置角度前，先停止后台的移动线程 ---
        if stop_previous_move:
            self._stop_background_move()
        
        target_angle = self._clamp(angle, MIN_ANGLE, MAX_ANGLE)
        pwm_value = self._angle_to_pwm_value(target_angle)
        
        pi.pwmWrite(self.pin, pwm_value)
        if update_current_angle:
            self._current_angle = target_angle

    def set_angle_with_speed_limit(self, target_angle, speed_dps=60):
        """
        以限制的速度从当前角度平滑移动到目标角度 (非阻塞)。
        这会启动一个后台线程来处理移动。
        """
        # <--- 5. 启动移动前，也先停止上一个移动线程，防止冲突 ---
        self._stop_background_move()
        
        # 清除停止标志，准备启动新线程
        self._stop_move.clear()
        
        # 创建并启动后台线程，将真正的移动逻辑交给 _move_routine 方法
        self._move_thread = threading.Thread(
            target=self._move_routine, 
            args=(target_angle, speed_dps),
            daemon=True # 设置为守护线程，主程序退出时它会自动退出
        )
        self._move_thread.start()

    def _stop_background_move(self):
        """一个辅助方法，用于安全地停止后台移动线程"""
        if self._move_thread and self._move_thread.is_alive():
            self._stop_move.set()  # 设置停止标志
            self._move_thread.join(timeout=0.1) # 等待一小会儿让线程退出

    def _move_routine(self, target_angle, speed_dps, time_interval=0.1, min_step_size=1e-6, 
                      acceleration_deg_left_in=4, acceleration_time_left_in=0.04,
                      acceleration_deg_left_out=6, acceleration_time_left_out=0.04,
                      acceleration_deg_right_in=3, acceleration_time_right_in=0.04,
                      acceleration_deg_right_out=5, acceleration_time_right_out=0.04):
        """
        【这是在后台线程中运行的核心逻辑】
        包含了原先的阻塞循环，但现在它在自己的线程里运行。
        """
        target_angle = self._clamp(target_angle, MIN_ANGLE, MAX_ANGLE)
        # in: True; out: False
        in_out_flag = abs(self._current_angle - self.servo_center_deg) > abs(target_angle - self.servo_center_deg)
        start_angle = self._current_angle
        angle_diff = target_angle - start_angle

        if abs(angle_diff) < 0.1:
            self.set_angle(target_angle, stop_previous_move=False)
            return

        duration_s = abs(angle_diff) / float(speed_dps)
        num_steps = max(1, int(duration_s / time_interval))
        num_steps = min(num_steps, int(abs(angle_diff) / min_step_size))
        step_size = angle_diff / num_steps if num_steps > 0 else 0
        time_step_size = duration_s / num_steps if num_steps > 0 else 0
        print(f"平滑移动: {start_angle:.1f}° -> {target_angle:.1f}°，共 {num_steps} 步，每步 {step_size:.2f}°，每步间隔 {time_step_size:.3f}s")

        for i in range(1, num_steps + 1):
            # <--- 6. 在每一步循环前，检查是否收到了停止信号 ---
            if self._stop_move.is_set():
                # 如果收到信号，立即退出循环，线程结束
                return

            commanded_angle = start_angle + step_size * i
            
            if in_out_flag:
                if step_size > 0:
                    acceleration_deg=acceleration_deg_left_in
                    acceleration_time=acceleration_time_left_in
                else:
                    acceleration_deg=acceleration_deg_right_in
                    acceleration_time=acceleration_time_right_in
            else:
                if step_size > 0:
                    acceleration_deg=acceleration_deg_left_out
                    acceleration_time=acceleration_time_left_out
                else:
                    acceleration_deg=acceleration_deg_right_out
                    acceleration_time=acceleration_time_right_out
            
            acceleration_angle = commanded_angle - step_size + (acceleration_deg if step_size > 0 else -acceleration_deg)
            print(f"  步骤 {i}/{num_steps}: 目标 {commanded_angle:.2f}° (加速到 {acceleration_angle:.2f}°)")
            
            if acceleration_deg > 0:
                self.set_angle(acceleration_angle, stop_previous_move=False, update_current_angle=False)
                time.sleep(acceleration_time)
            
            self.set_angle(commanded_angle, stop_previous_move=False)
            time.sleep(time_step_size-acceleration_time)
        
        # 确保最后能准确到达目标位置（如果没有被中途停止）
        if not self._stop_move.is_set():
            self.set_angle(target_angle, stop_previous_move=False)

    def cleanup(self):
        """清理资源，关闭PWM输出，并确保后台线程已停止"""
        print(f"\n清理舵机资源 (Pin {self.pin})...")
        # <--- 7. 在清理前，确保移动线程已停止 ---
        self._stop_background_move()
        
        pi.pwmWrite(self.pin, 0)
        pi.pinMode(self.pin, GPIO.INPUT)


def main():
    servo = None # 在 try 外部声明
    try:
        servo = Servo(pin=SERVO_PIN)
        
        print("初始化：回到 0 度")
        servo.set_angle_with_speed_limit(0, speed_dps=180) # 用较快速度回中
        
        print("\n控制说明：")
        print("- 输入 a/d: 步进 +/-10 度 (直接设置)")
        print("- 输入 z/c: 直接跳到 -90/+90 度")
        print("- 输入 g <角度>: 以慢速移动到指定角度 (例如: g 45)")
        print("- 输入 q: 退出")
        print(f"角度范围：{MIN_ANGLE}° ~ {MAX_ANGLE}°")

        while True:
            print(f"当前角度：{servo.current_angle:.1f}°")
            cmd_input = input("请输入指令：").strip().lower()
            parts = cmd_input.split()
            
            if not parts:
                continue

            cmd = parts[0]

            if cmd == 'q':
                break
            elif cmd == 'a':
                target = servo.current_angle - 10 # 调整方向以符合直觉
                servo.set_angle(target)
                time.sleep(0.04) # 确保有时间让舵机响应
                target += 9
                servo.set_angle(target) # 再次设置以确保到位
            elif cmd == 'd':
                target = servo.current_angle + 10 # 调整方向以符合直觉
                servo.set_angle(target)
                time.sleep(0.04) # 确保有时间让舵机响应
                target -= 9
                servo.set_angle(target) # 再次设置以确保到位
            elif cmd == 'z':
                servo.set_angle(-90)
            elif cmd == 'c':
                servo.set_angle(90)
            elif cmd == 'g':
                if len(parts) > 1:
                    try:
                        angle = float(parts[1])
                        # servo.set_angle(angle) # 使用限速移动
                        servo.set_angle_with_speed_limit(angle, speed_dps=5) # 用较慢速度移动
                    except ValueError:
                        print(f"错误: '{parts[1]}' 不是一个有效的角度数值。")
                else:
                    print("错误: 'g' 指令需要一个角度参数，例如: g 45")
            else:
                print("无效指令")

    except (KeyboardInterrupt, RuntimeError) as e:
        print(f"\n程序中止: {e}")
    finally:
        if servo:
            # 回到中位再清理
            servo.set_angle_with_speed_limit(0)
            servo.cleanup()

if __name__ == "__main__":
    main()