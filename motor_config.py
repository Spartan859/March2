# motor_config.py
# This script configures the ODrive's motor settings.

print("Starting motor configuration...")

odrv0.config.dc_max_negative_current = -20

# 刹车电阻值，单位欧姆
odrv0.config.brake_resistance = 3.0
# 启用刹车电阻
odrv0.config.enable_brake_resistor = True

# axis0 配置
# 电机类型，0 表示高电流电机
odrv0.axis0.motor.config.motor_type = 0
# 电机极对数
odrv0.axis0.motor.config.pole_pairs = 14
# 电流限制，单位安培
odrv0.axis0.motor.config.current_lim = 500
# 校准电流，单位安培
odrv0.axis0.motor.config.calibration_current = 10
# 请求的电流范围，单位安培
odrv0.axis0.motor.config.requested_current_range = 90
# 电阻校准最大电压，单位伏特
odrv0.axis0.motor.config.resistance_calib_max_voltage = 4

# 编码器模式，设置为增量式
odrv0.axis0.encoder.config.mode = ENCODER_MODE_INCREMENTAL
# 编码器每转计数 (CPR)
odrv0.axis0.encoder.config.cpr = 8192
# 使用编码器索引信号
odrv0.axis0.encoder.config.use_index = True
# 编码器带宽
odrv0.axis0.encoder.config.bandwidth = 1000

# 速度限制
odrv0.axis0.controller.config.vel_limit = 30
# 位置增益
odrv0.axis0.controller.config.pos_gain = 20.0
# 速度增益
odrv0.axis0.controller.config.vel_gain = 0.16
# 速度积分增益
odrv0.axis0.controller.config.vel_integrator_gain = 0.33

# axis1 配置（与 axis0 相同）
odrv0.axis1.motor.config.motor_type = 0
odrv0.axis1.motor.config.pole_pairs = 14
odrv0.axis1.motor.config.current_lim = 500
odrv0.axis1.motor.config.calibration_current = 10
odrv0.axis1.motor.config.requested_current_range = 90
odrv0.axis1.motor.config.resistance_calib_max_voltage = 4

odrv0.axis1.encoder.config.mode = ENCODER_MODE_INCREMENTAL
odrv0.axis1.encoder.config.cpr = 8192
odrv0.axis1.encoder.config.use_index = True
odrv0.axis1.encoder.config.bandwidth = 1000

odrv0.axis1.controller.config.vel_limit = 30
odrv0.axis1.controller.config.pos_gain = 20.0
odrv0.axis1.controller.config.vel_gain = 0.16
odrv0.axis1.controller.config.vel_integrator_gain = 0.33

# 实时绘图指令 (位置)
# start_liveplotter(lambda: [
#     odrv0.axis0.pos_estimate,
#     odrv1.axis0.pos_estimate,
# ])

# 保存配置指令
odrv0.save_configuration()

print("Motor configuration script finished.")