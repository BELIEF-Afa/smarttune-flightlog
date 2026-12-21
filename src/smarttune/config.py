"""阈值、默认值与常量"""

VERSION = '0.9.7'

# 质量门阈值（可在命令行用 --vibe-warn 等覆盖）
THRESH = {
    'imu_min_hz': 100.0,       # 低于此值做不了谐振频谱
    'vibe_warn': 30.0,         # ArduPilot VIBE p95 偏高（VIBE 单位 m/s²，AP 的常用标尺）
    'vibe_fail': 60.0,         # ArduPilot VIBE p95 严重
    # PX4 accel_vibration_metric 是另一个量（加速度高频分量的幅值），官方 Flight Review 画的是
    # 绿 4.905 / 橙 9.81 m/s² 两条线（flight_review configured_plots.py，PX4 ≥1.13 单位才是 m/s²）
    'vibe_px4_warn': 4.905,
    'vibe_px4_fail': 9.81,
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
    'ATC_RAT_PIT_P': 0.135, 'ATC_RAT_PIT_I': 0.135, 'ATC_RAT_PIT_D': 0.0036,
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
    'ATC_RAT_PIT_P', 'ATC_RAT_PIT_I', 'ATC_RAT_PIT_D',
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


# ─────────────── PX4（v1.18，取自 ~/px4 参数 yaml 与 PX4_PARAM_TABLE） ───────────────

# PX4 v1.18 参数默认值（从 ~/px4 的 *params.yaml 里抄的 default）
PX4_DEFAULTS = {
    'MC_ROLLRATE_P': 0.15, 'MC_ROLLRATE_I': 0.2, 'MC_ROLLRATE_D': 0.003,
    'MC_PITCHRATE_P': 0.15, 'MC_PITCHRATE_I': 0.2, 'MC_PITCHRATE_D': 0.003,
    'MC_YAWRATE_P': 0.2, 'MC_YAWRATE_I': 0.1, 'MC_YAWRATE_D': 0.0,
    'MC_ROLL_P': 4.0, 'MC_PITCH_P': 4.0, 'MC_YAW_P': 2.8,
    'MC_REF_FF': 0.0, 'MC_MAN_TILT_TAU': 0.0, 'MC_YAW_TQ_CUTOFF': 2.0, 'MC_AIRMODE': 0,
    'MPC_ACC_HOR': 3.0, 'MPC_JERK_MAX': 8.0, 'MPC_MAN_TILT_MAX': 35.0,
    'MPC_THR_HOVER': 0.5, 'MPC_Z_VEL_MAX_UP': 3.0, 'MPC_Z_VEL_MAX_DN': 1.5,
    'MPC_ACC_UP_MAX': 4.0, 'MPC_ACC_DOWN_MAX': 3.0, 'MPC_ALT_MODE': 2, 'MPC_POS_MODE': 4,
    'EKF2_HGT_REF': 1, 'EKF2_RNG_CTRL': 1, 'IMU_GYRO_CUTOFF': 40.0,
    'IMU_DGYRO_CUTOFF': 20.0, 'MPC_ACC_HOR_MAX': 5.0, 'MPC_TILTMAX_AIR': 45.0,
    'MPC_MAN_Y_TAU': 0.08, 'MPC_THR_MAX': 1.0, 'MPC_MANTHR_MIN': 0.08,
    'MC_ROLLRATE_FF': 0.0, 'MC_PITCHRATE_FF': 0.0, 'MC_YAWRATE_FF': 0.0,
    'MC_ROLLRATE_MAX': 220.0, 'MC_YAWRATE_MAX': 200.0, 'MPC_XY_VEL_MAX': 12.0,
    'MPC_XY_VEL_X_MAX': 12.0, 'MPC_XY_VEL_Y_MAX': 12.0,
    'IMU_GYRO_DNF_EN': 0, 'IMU_GYRO_NF0_FRQ': 0.0, 'IMU_GYRO_NF0_BW': 20.0,
    'IMU_GYRO_NF1_FRQ': 0.0, 'IMU_GYRO_NF1_BW': 20.0,
    'IMU_GYRO_FFT_EN': 1, 'IMU_GYRO_FFT_MIN': 30.0, 'IMU_GYRO_FFT_MAX': 150.0,
}

# PX4 报告参数体检表里展示的字段
PX4_PARAM_TABLE = [
    'MC_ROLLRATE_P', 'MC_ROLLRATE_I', 'MC_ROLLRATE_D',
    'MC_PITCHRATE_P', 'MC_PITCHRATE_I', 'MC_PITCHRATE_D',
    'MC_YAWRATE_P', 'MC_YAWRATE_I', 'MC_YAWRATE_D',
    'MC_ROLL_P', 'MC_PITCH_P', 'MC_YAW_P', 'MC_REF_FF', 'MC_MAN_TILT_TAU',
    'MC_AIRMODE', 'MC_YAW_TQ_CUTOFF', 'IMU_GYRO_CUTOFF',
    'MPC_THR_HOVER', 'MPC_ACC_HOR', 'MPC_JERK_MAX', 'MPC_MAN_TILT_MAX',
    'MPC_Z_VEL_MAX_UP', 'MPC_Z_VEL_MAX_DN', 'MPC_ACC_UP_MAX', 'MPC_ACC_DOWN_MAX',
    'MPC_ALT_MODE', 'MPC_POS_MODE', 'EKF2_HGT_REF', 'EKF2_RNG_CTRL',
    'MPC_ACC_HOR_MAX', 'MPC_TILTMAX_AIR', 'MPC_MAN_Y_TAU', 'MPC_THR_MAX',
    'MPC_MANTHR_MIN', 'IMU_DGYRO_CUTOFF', 'MC_ROLLRATE_FF', 'MC_PITCHRATE_FF',
    'MC_YAWRATE_FF', 'MC_ROLLRATE_MAX', 'MC_YAWRATE_MAX', 'MPC_XY_VEL_MAX',
    'IMU_GYRO_DNF_EN', 'IMU_GYRO_NF0_FRQ', 'IMU_GYRO_NF0_BW',
    'IMU_GYRO_NF1_FRQ', 'IMU_GYRO_NF1_BW', 'IMU_GYRO_FFT_EN',
]

# PX4 参数含义（大白话）
PX4_PARAM_INFO = {
    'MC_ROLLRATE_P': '横滚速率环的 P：陀螺测到的角速度和摇杆要的差多少，就按比例给多少力矩。'
                     'P 大反应快但容易高频抖。',
    'MC_ROLLRATE_I': '横滚速率环的 I：把长期消不掉的差值攒成力矩，抗重心偏、抗风。',
    'MC_ROLLRATE_D': '横滚速率环的 D：看角速度变化趋势提前刹车、压 P 带出来的振铃；同时把陀螺噪声放大进电机。',
    'MC_PITCHRATE_P': '俯仰速率环的 P，同横滚。',
    'MC_PITCHRATE_I': '俯仰速率环的 I，同横滚。',
    'MC_PITCHRATE_D': '俯仰速率环的 D，同横滚。',
    'MC_YAWRATE_P': '偏航速率环的 P：偏航靠桨的反扭矩，力气小，响应天生比横滚慢。',
    'MC_YAWRATE_I': '偏航速率环的 I：偏航最需要积分，要一直对抗反扭矩和侧风。',
    'MC_YAWRATE_D': '偏航速率环的 D：偏航噪声大，默认 0，加了经常得不偿失。',
    'MC_ROLL_P': '姿态外环 P：差多少度 × P = 要多大的横滚角速度（给速率环）。',
    'MC_PITCH_P': '姿态外环 P，同横滚。',
    'MC_YAW_P': '航向外环 P：差多少度 × P = 要多大的偏航角速度。',
    'MC_REF_FF': '参考模型前馈（0–1）：越大杆量到姿态指令越“硬”；1.0 会让静悬陀螺抖动明显变大。',
    'MC_MAN_TILT_TAU': '摇杆→倾斜指令的一阶滤波时间常数（s）：越大推杆越“肉”，0 是不滤波。',
    'MC_AIRMODE': '机型空气动力系数（0 多旋翼/1 有桨保护罩…）：管下降时允许多大负推力。',
    'MC_YAW_TQ_CUTOFF': '偏航力矩输出的低通截止频率（Hz）：越低越顺，但偏航更肉、相位更滞后。',
    'IMU_GYRO_CUTOFF': '陀螺总低通截止频率（Hz）：控制最上游的滤波，降它更稳更慢，升它更快更噪。',
    'MPC_THR_HOVER': '悬停油门（0–1 归一化推力）：定高/定点靠它分配推力，必须等于实际悬停所需推力。',
    'MPC_ACC_HOR': '定点模式满杆期望水平加速度（a = 2·stick·ACC_HOR）：越大推杆越有劲。',
    'MPC_JERK_MAX': '加速度变化率上限（m/s³）：竖向油门与水平刹车共用，越小越柔、刹得越晚。',
    'MPC_MAN_TILT_MAX': '手动模式摇杆能要到的最大倾角（°），全模式共用，APM 默认 30°。',
    'MPC_Z_VEL_MAX_UP': '手动上升最大速度（m/s）：满杆只能到这个速度。',
    'MPC_Z_VEL_MAX_DN': '手动下降最大速度（m/s）。',
    'MPC_ACC_UP_MAX': '上升加速度上限（m/s²）：决定往上加力有多快。',
    'MPC_ACC_DOWN_MAX': '下降加速度上限（m/s²）：松杆后往下压有多快、会不会续坠。',
    'MPC_ACC_HOR_MAX': '水平加速度上限（m/s²）：MPC_ACC_HOR 被它截断。',
    'MPC_TILTMAX_AIR': '自动模式最大倾角（°）：自动/任务/RTL 用，手动用 MPC_MAN_TILT_MAX。',
    'MPC_MAN_Y_TAU': '偏航杆→偏航速率指令的一阶滤波时间常数（s）：默认 0.08，越小偏航越快跟上。',
    'MPC_THR_MAX': '最大归一化推力上限（1.0）。',
    'MPC_MANTHR_MIN': '手动模式最低油门对应的归一化推力。',
    'IMU_DGYRO_CUTOFF': '角加速度（D 项）低通截止频率（Hz）：默认 20，D 项噪声大时别调高。',
    'MC_ROLLRATE_FF': '横滚速率环前馈：按角加速度指令前馈，0 = 关。',
    'MC_PITCHRATE_FF': '俯仰速率环前馈，0 = 关。',
    'MC_YAWRATE_FF': '偏航速率环前馈，0 = 关。',
    'MC_ROLLRATE_MAX': '横滚最大角速度指令（deg/s）。',
    'MC_YAWRATE_MAX': '偏航最大角速度指令（deg/s）。',
    'MPC_XY_VEL_MAX': '定点模式最大水平速度（m/s）：默认 12。',
    'MPC_ALT_MODE': '定高方式：0 以气压/EKF 高度为准，2 贴地保持（跟着地高走，遇坡会起伏）。',
    'MPC_POS_MODE': '定点模式摇杆映射：4 加速度模式（带写死的 expo），3 速度模式等。',
    'EKF2_HGT_REF': 'EKF 高度基准：0 气压，1 GNSS（出厂默认），2 测距仪，3 视觉。',
    'EKF2_RNG_CTRL': '测距仪高度融合：0 关，1 开，2 条件开启（有有效数据才用）。',
    'IMU_GYRO_DNF_EN': '陀螺动态陷波开关（位掩码）：bit0=1 用 ESC 转速，bit1=2 用在机 FFT 找峰；'
                       '0 = 关。开了才会把桨/机架那根谐振频率自动压下去。',
    'IMU_GYRO_NF0_FRQ': '陀螺静态陷波 1 的中心频率（Hz）：0 = 关，填测到的谐振频率（如 140）。',
    'IMU_GYRO_NF0_BW': '陀螺静态陷波 1 的带宽（Hz）：默认 20，压不干净可放宽到 25–30。',
    'IMU_GYRO_NF1_FRQ': '陀螺静态陷波 2 的中心频率（Hz）：0 = 关，用于第二个峰簇（如 77 Hz 那根）。',
    'IMU_GYRO_NF1_BW': '陀螺静态陷波 2 的带宽（Hz）：默认 20。',
    'IMU_GYRO_FFT_EN': '在机陀螺 FFT 开关（默认 1）：开它才有 sensor_gyro_fft 峰频，动态陷波也靠它。',
}
