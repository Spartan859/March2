from __future__ import annotations

import threading
import time
import os
from pathlib import Path
import sys

try:
    import yaml
except ImportError:
    yaml = None

try:
    import odrive
    from odrive.enums import AxisState, ControlMode
except ImportError:
    print("错误: ODrive 库未安装。请运行 'pip install odrive' 进行安装。")
    sys.exit(1)


DEFAULT_CONFIG = {
    'drivewheel_axis_index': 0,
    'velocity': 1.0,
    'odrive_timeout': 10.0,
}


def load_config(path: str | os.PathLike) -> dict:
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
    ODrive 驱动轮键盘控制类。
    - 连接到 ODrive。
    - 执行电机校准。
    - 通过键盘输入控制电机速度。
    """
    def __init__(self,
                 drivewheel_axis_index: int = 0,
                 velocity: float = 1.0,
                 odrive_timeout: float = 10.0):
        self.drivewheel_axis_index = drivewheel_axis_index
        self.velocity = velocity
        self.odrive_timeout = odrive_timeout

        self.odrive = None
        self.axis = None
        self.stop_event = threading.Event()
        self._ctrl_thread: threading.Thread | None = None

    def connect_odrive(self):
        """查找并连接到 ODrive，然后进行校准和设置。"""
        print("正在查找 ODrive...")
        try:
            self.odrive = odrive.find_any(timeout=self.odrive_timeout)
            self.axis = getattr(self.odrive, f"axis{self.drivewheel_axis_index}")
            print(f"成功找到 ODrive, 固件版本: {self.odrive.fw_version_major}.{self.odrive.fw_version_minor}.{self.odrive.fw_version_revision}")
        except Exception as e:
            raise RuntimeError(f"连接 ODrive 失败: {e}")

        print("正在执行自检 (电机校准)...")
        # 如果电机或编码器未校准，则执行完整的校准序列
        if not self.axis.motor.is_calibrated or not self.axis.encoder.is_ready:
            self.axis.requested_state = AxisState.FULL_CALIBRATION_SEQUENCE
            t0 = time.time()
            while time.time() - t0 < 25.0: # 校准超时时间
                if self.axis.current_state == AxisState.IDLE:
                    break
                if self.axis.error != 0:
                    print(f"校准失败，错误码: {self.axis.error}")
                    odrive.utils.dump_errors(self.odrive)
                    raise RuntimeError("ODrive 校准失败。")
                time.sleep(0.1)
        
        # 检查校准结果
        if not self.axis.motor.is_calibrated or not self.axis.encoder.is_ready:
            raise RuntimeError("校准未成功完成。")

        print("自检完成，进入闭环速度控制模式。")
        self.axis.requested_state = AxisState.CLOSED_LOOP_CONTROL
        time.sleep(0.5)
        self.axis.controller.config.control_mode = ControlMode.VELOCITY_CONTROL
        time.sleep(0.5)
        print("系统准备就绪。")

    def start(self):
        """启动键盘控制循环。"""
        self._ctrl_thread = threading.Thread(target=self._keyboard_control_loop, daemon=True)
        self._ctrl_thread.start()

    def stop(self):
        """停止电机并关闭程序。"""
        self.stop_event.set()
        if self.axis:
            try:
                self.axis.requested_state = AxisState.IDLE
                self.axis.controller.input_vel = 0.0
            except Exception as e:
                print(f"停止电机时出错: {e}")
        print("程序已停止。")

    def _keyboard_control_loop(self):
        """
        通过键盘输入控制电机：
        'w' - 正转
        's' - 反转
        'x' - 停止
        'q' - 退出
        """
        print("\n--- 键盘控制模式 ---")
        print("  w: 正转 (速度: {:.2f} turns/s)".format(self.velocity))
        print("  s: 反转 (速度: -{:.2f} turns/s)".format(self.velocity))
        print("  x: 停止电机")
        print("  q: 退出程序")
        print("--------------------")

        while not self.stop_event.is_set():
            try:
                cmd = input("请输入指令: ").lower()
                if cmd == 'w':
                    print(f"指令: 正转, 速度: {self.velocity}")
                    self.axis.controller.input_vel = self.velocity
                elif cmd == 's':
                    print(f"指令: 反转, 速度: {-self.velocity}")
                    self.axis.controller.input_vel = -self.velocity
                elif cmd == 'x':
                    print("指令: 停止")
                    self.axis.controller.input_vel = 0.0
                elif cmd == 'q':
                    print("指令: 退出")
                    self.stop()
                    break
                else:
                    print("无效指令，请重新输入。")
            except (EOFError, KeyboardInterrupt):
                self.stop()
                break
            except Exception as e:
                print(f"控制循环中发生错误: {e}")
                self.stop()
                break

def main():
    """主函数，加载配置并启动控制器。"""
    # 定位到脚本所在目录的 config.yaml
    cfg_path = Path(__file__).parent / 'config.yaml'
    
    try:
        cfg = load_config(cfg_path)
        ctrl = MarchCtrl(drivewheel_axis_index=cfg.get('drivewheel_axis_index'),
                         velocity=cfg.get('velocity'),
                         odrive_timeout=cfg.get('odrive_timeout'))
        
        ctrl.connect_odrive()
        ctrl.start()
        
        # 等待控制线程结束
        while ctrl._ctrl_thread and ctrl._ctrl_thread.is_alive():
            ctrl._ctrl_thread.join(timeout=0.5)

    except RuntimeError as e:
        print(f"程序启动失败: {e}")
    except KeyboardInterrupt:
        print("\n检测到 Ctrl+C，正在停止...")
    finally:
        # 确保在退出前停止电机
        if 'ctrl' in locals() and ctrl:
            ctrl.stop()
        print("程序已退出。")


if __name__ == '__main__':
    main()
