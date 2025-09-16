#!/usr/bin/env python3
# -*- coding: utf-8 -*-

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
    """
    def __init__(self, pin):
        self.pin = pin
        self._current_angle = 0.0

        # Orange Pi 上通常需要使用 wiringPiSetupSys() 或其他特定初始化
        # 我们先尝试标准的 wiringPiSetup()
        if pi.wiringPiSetup() == -1:
            raise RuntimeError("错误: WiringPi 初始化失败。请检查权限(尝试sudo运行)。")

        # --- 初始化硬件PWM ---
        pi.pinMode(self.pin, GPIO.PWM_OUTPUT)
        # pi.pwmSetMode(self.pin, GPIO.PWM_MODE_MS)
        # pi.pwmSetClock(self.pin, PWM_CLOCK_DIVISOR)
        pi.pwmSetRange(self.pin, PWM_RANGE)
        
        print(f"舵机控制器已在 Orange Pi wPi Pin {self.pin} 上通过硬件PWM初始化。")
        print(f"时钟: 150MHz, PWM频率: 50Hz, 分辨率: {PWM_RANGE}, 脉宽值范围: {MIN_PWM_VALUE}-{MAX_PWM_VALUE}")

    def _angle_to_pwm_value(self, angle):
        """核心：将角度 (-90 ~ 90) 线性映射到PWM写入值 (50 ~ 250)"""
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

    def set_angle(self, angle):
        """直接设置舵机到目标角度"""
        target_angle = self._clamp(angle, MIN_ANGLE, MAX_ANGLE)
        pwm_value = self._angle_to_pwm_value(target_angle)
        
        pi.pwmWrite(self.pin, pwm_value)
        
        self._current_angle = target_angle

    def set_angle_with_speed_limit(self, target_angle, speed_dps=60):
        """以限制的速度从当前角度平滑移动到目标角度"""
        target_angle = self._clamp(target_angle, MIN_ANGLE, MAX_ANGLE)
        start_angle = self._current_angle
        angle_diff = target_angle - start_angle

        if abs(angle_diff) < 0.1:
            self.set_angle(target_angle)
            return

        duration_s = abs(angle_diff) / float(speed_dps)
        num_steps = max(1, int(duration_s / 0.02))
        step_size = angle_diff / num_steps

        for i in range(1, num_steps + 1):
            commanded_angle = start_angle + step_size * i
            self.set_angle(commanded_angle)
            time.sleep(0.02)
        self.set_angle(target_angle)

    def cleanup(self):
        """清理资源，关闭PWM输出"""
        print(f"\n清理舵机资源 (Pin {self.pin})...")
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
                target = servo.current_angle - 1 # 调整方向以符合直觉
                servo.set_angle(target)
            elif cmd == 'd':
                target = servo.current_angle + 1 # 调整方向以符合直觉
                servo.set_angle(target)
            elif cmd == 'z':
                servo.set_angle(-90)
            elif cmd == 'c':
                servo.set_angle(90)
            elif cmd == 'g':
                if len(parts) > 1:
                    try:
                        angle = float(parts[1])
                        servo.set_angle_with_speed_limit(angle, speed_dps=5) # 使用限速移动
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