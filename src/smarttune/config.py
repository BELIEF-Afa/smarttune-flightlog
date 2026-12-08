"""阈值、默认值与常量"""

VERSION = '0.5.0'

# 质量门阈值（可在命令行用 --vibe-warn 等覆盖）
THRESH = {
    'imu_min_hz': 100.0,       # 低于此值做不了谐振频谱
    'vibe_warn': 30.0,         # VibeZ p95 偏高
    'vibe_fail': 60.0,         # VibeZ p95 严重
    'motor_sat_pct': 5.0,      # 贴上限时间占比
    'attitude_fail_deg': 60.0, # 姿态超过此角度视为失控
    'd_over_p': 0.10,          # D/P 比值警戒线
    'hover_mismatch': 0.15,    # MOT_THST_HOVER 与实测偏差
    'step_std_pre': 6.0,       # 阶跃判别预置段允许的最大残差（deg/s），>= 才会保留
    'step_std_post_ratio': 0.35, # 阶跃响应允许的后置残差比例
    'motor_hover_lo': 1400.0,  # 悬停油门区间下界（PWM）
    'motor_hover_hi': 1750.0,  # 悬停油门区间上界（PWM）
}

# ArduCopter 4.6 默认值
DEFAULTS = {
    'ATC_RAT_RLL_P': 0.135, 'ATC_RAT_RLL_I': 0.135, 'ATC_RAT_RLL_D': 0.0036,
    'ATC_RAT_PIT_P': 0.135, 'ATC_RAT_PIT_D': 0.0036,
    'ATC_RAT_YAW_P': 0.18, 'ATC_RAT_YAW_I': 0.018, 'ATC_RAT_YAW_D': 0.0,
    'ATC_ANG_RLL_P': 4.5, 'ATC_ANG_PIT_P': 4.5,
    'ATC_RAT_RLL_FLTD': 20, 'ATC_RAT_RLL_FLTE': 0, 'ATC_RAT_RLL_FLTT': 20,
    'INS_GYRO_FILTER': 20, 'INS_ACCEL_FILTER': 10,
    'INS_HNTCH_ENABLE': 0, 'INS_LOG_BAT_MASK': 0,
    'ATC_RAT_RLL_SMAX': 0.0, 'MOT_THST_HOVER': 0.35,
}

# 报告参数体检表里展示的字段
PARAM_TABLE = [
    'ATC_RAT_RLL_P', 'ATC_RAT_RLL_I', 'ATC_RAT_RLL_D',
    'ATC_RAT_RLL_FLTD', 'ATC_RAT_RLL_FLTE', 'ATC_ANG_RLL_P',
    'ATC_RAT_YAW_P', 'ATC_RAT_YAW_I', 'ATC_RAT_YAW_D',
    'INS_GYRO_FILTER', 'INS_HNTCH_ENABLE', 'INS_LOG_BAT_MASK',
    'ATC_RAT_RLL_SMAX', 'MOT_THST_HOVER',
]

# 参数含义（报告里解释用）
PARAM_INFO = {
    'ATC_RAT_RLL_P': '横滚速率环的 P。摇杆要多少度/秒，它按"差多少"成比例给力矩。'
                     'P 大反应快但容易高频抖；P 小跟不动、手感发软。单位 s/rad，量程 0.01–0.5。',
    'ATC_RAT_RLL_I': '横滚速率环的 I。把长期消不掉的速率误差一点点攒成力矩，负责抗风、稳住姿态。'
                     'I 大会在急停、刹车后来回摆（积分饱和）。单位 1/rad。',
    'ATC_RAT_RLL_D': '横滚速率环的 D。看速率的变化趋势提前"刹车"，压住 P 带出来的振铃。'
                     '它同时把陀螺噪声放大成电机抖动，所以振动大时 D 越大越糟。单位 s²/rad，量程 0–0.05。',
    'ATC_RAT_RLL_FLTD': 'D 项的低通滤波截止频率（Hz）。越低越平滑、但相位滞后越大（容易引出低频摆）；'
                        '越高越灵敏、噪声也跟着进来。默认 20 Hz。',
    'ATC_RAT_RLL_FLTE': '误差信号的低通滤波（Hz）。默认 0 表示关闭，误差直通，D 会直接吃进陀螺噪声。',
    'ATC_ANG_RLL_P': '角度环（外环）的 P。把"差多少度"换算成"要多大的角速率"，也就是给内环下达目标。'
                     '它比速率环大三十多倍是正常的（量纲不同）。默认 4.5。',
    'ATC_RAT_YAW_P': '偏航速率环的 P。偏航靠桨的反扭矩，力气小、响应慢，所以 P 通常比横滚大。',
    'ATC_RAT_YAW_I': '偏航速率环的 I。偏航最需要 I：要一直对抗螺旋桨的反扭矩和侧风。',
    'ATC_RAT_YAW_D': '偏航速率环的 D。默认 0——偏航噪声大，加 D 往往得不偿失。',
    'INS_GYRO_FILTER': '陀螺仪的总滤波截止频率（Hz）。姿态控制最上游的一道滤波。'
                       '调低能压噪声，但会牺牲响应速度。默认 20。',
    'INS_HNTCH_ENABLE': '谐波陷波器的总开关。开着的时候只把桨/机架那一个谐振频率压下去，'
                        '不牺牲其它频段——这是治振动的正路，比调 PID 有效得多。',
    'INS_LOG_BAT_MASK': '批量采样日志开关。打开才会记录几百 Hz 的原始 IMU，做 FFT 找谐振频率全靠它。'
                        '不开，任何工具都算不出振动频率。',
    'ATC_RAT_RLL_SMAX': 'P+D 输出的压摆率上限。0 = 不限。设了以后，当 P+D 的输出变化太快（高频振荡），'
                        '飞控会自动把增益压下来，是一根"防高频抖"的保险丝。',
    'MOT_THST_HOVER': '悬停油门比例（0–1）。飞控靠它做高度控制和油门前馈，必须接近实测值，'
                      '否则定高、自动模式会飘。',
}

ERR_NAMES = {
    1: 'MAIN', 2: 'RADIO', 3: 'COMPASS', 4: 'OPTFLOW', 5: 'FAILSAFE_RADIO',
    6: 'FAILSAFE_BATT', 7: 'FAILSAFE_GPS', 8: 'FAILSAFE_GCS', 9: 'FAILSAFE_FENCE',
    10: 'FLIGHT_MODE', 11: 'GPS', 12: 'CRASH_CHECK', 13: 'FLIP', 14: 'AUTOTUNE',
    15: 'PARACHUTES', 16: 'EKFCHECK', 17: 'FAILSAFE_EKFINAV', 18: 'BARO', 19: 'CPU',
    20: 'FAILSAFE_ADSB', 21: 'TERRAIN', 22: 'NAVIGATION', 23: 'FAILSAFE_TERRAIN',
    24: 'EKF_PRIMARY', 25: 'THRUST_LOSS_CHECK', 26: 'FAILSAFE_SENSORS',
    27: 'FAILSAFE_LEAK', 28: 'PILOT_INPUT', 29: 'FAILSAFE_VIBE', 30: 'INTERNAL_ERROR',
}

COLOR = {'ok': '#2e7d32', 'warn': '#ef6c00', 'fail': '#c62828', 'major': '#c62828', 'info': '#1565c0'}
LABEL = {'ok': '正常', 'warn': '注意', 'fail': '不合格', 'major': '重要', 'info': '提示'}
