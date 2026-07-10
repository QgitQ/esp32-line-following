# ============================================================
# ESP32 五路模拟灰度循迹 - 基础二值循迹版
#
# 功能：
# - 启动时自动采集白底 ADC，生成每一路的黑线判断阈值。
# - 支持传感器测试、电机测试、基础循迹三种模式。
# - 循迹控制只使用五路传感器的黑/白二值结果。
# - 丢线时根据最近一次检测到黑线的位置继续找线。
#
# 传感器编号：
# - S1：最左侧
# - S2：左中
# - S3：中间
# - S4：右中
# - S5：最右侧
#
# 速度约定：
# - drive_motors(left, right) 的 left/right 是左右轮速度。
# - 正数表示前进，负数表示后退。
# - 速度范围限制为 -100 ~ 100。
# ============================================================

from machine import Pin, PWM, ADC
import time

# ESP32 的 ADC2 在 WiFi 打开时可能不稳定。
# 这里尝试导入 network，后续启动时会关闭 WiFi。
try:
    import network
except ImportError:
    network = None


# ============================================================
# 1. 运行模式与基础参数
# ============================================================

# 程序启动模式：
# - "sensor"：只读取并打印传感器数据，适合检查 ADC、阈值、黑线判断。
# - "motor" ：只让左右轮同速前进，适合检查电机方向和接线。
# - "line"  ：正式基础循迹模式。
RUN_MODE = "line"

# 循迹模式下是否打印调试信息。
# 离线跑车时建议 False；接串口调参时可以设 True。
DEBUG_PRINT = False

# 调试打印间隔，单位 ms。
DEBUG_INTERVAL_MS = 150

# 主循环间隔，单位 ms。
# 数值越小，控制响应越快；过小会增加抖动和串口打印压力。
CONTROL_INTERVAL_MS = 5

# 基础循迹速度。
# 这台车低速可能带不动，默认给到 72。
BASE_SPEED = 72

# 小偏差修正时，内侧轮的速度比例。
# 例如 0.5 表示一侧轮保持 BASE_SPEED，另一侧轮为 BASE_SPEED*0.5。
INNER_WHEEL_RATIO = 0.5


# ============================================================
# 2. 硬件引脚与电机映射
# ============================================================

# 五路 ADC 引脚，顺序必须是从左到右：S1, S2, S3, S4, S5。
SENSOR_PINS = (27, 33, 32, 35, 34)

# 如果实车发现传感器左右顺序整体反了，改成 True。
# True 会把读取结果整体反转，相当于 S1<->S5、S2<->S4。
SENSOR_REVERSED = False

# 传感器数量，固定五路。
SENSOR_COUNT = 5

# PWM 频率。20kHz 通常能减少电机啸叫。
PWM_FREQ = 20000

# 电机驱动引脚。
# M1 通道连接 GPIO13 / GPIO15。
# M2 通道连接 GPIO14 / GPIO25。
M1_IN1_GPIO = 13
M1_IN2_GPIO = 15
M2_IN1_GPIO = 14
M2_IN2_GPIO = 25

# 软件限幅。所有电机速度都会被限制到 -100~100。
MAX_SPEED = 100

# 当前小车的电机映射：
# - 左轮对应 M2，正数为左轮前进。
# - 右轮对应 M1，但右轮前进方向与 M1 正方向相反，所以驱动时需要取反。


# ============================================================
# 3. 黑线判断与启动标定参数
# ============================================================

# 黑线对应的 ADC 方向：
# - True ：黑线 ADC 高、白底 ADC 低。当前实测白底约 200、黑线约 300。
# - False：黑线 ADC 低、白底 ADC 高。
BLACK_ADC_HIGH = True

# 启动白底标定时间，单位 ms。
# 开机后这段时间内，五路传感器应主要放在白底上。
WHITE_CAL_MS = 1200

# 是否启用启动标定。
# - True ：启动时采集白底，并动态生成阈值。
# - False：直接使用 FIXED_THRESHOLDS。
AUTO_THRESHOLD = True

# 阈值比例余量。
# margin = max(white_base * WHITE_MARGIN_RATIO, MIN_LINE_DELTA)
WHITE_MARGIN_RATIO = 0.03

# 最小黑线强度门槛。
# 白底容易误判为黑线：增大，例如 38 / 45。
# 黑线识别不到：减小，例如 26 / 24。
MIN_LINE_DELTA = 32

# 固定阈值，仅在 AUTO_THRESHOLD=False 时使用。
# 顺序为 S1~S5。
FIXED_THRESHOLDS = [260, 260, 260, 260, 260]


# ============================================================
# 4. 全局状态
# ============================================================

# ADC 对象列表，由 init_sensors() 创建。
adc_channels = []

# 五路 ADC 平均值。
# adc_values[0] 对应 S1，adc_values[2] 对应中间 S3。
adc_values = [0] * SENSOR_COUNT

# 五路黑线判断结果。
# 1 表示该路检测到黑线，0 表示没有检测到黑线。
line_state = [0] * SENSOR_COUNT

# 启动标定得到的白底基线。
white_base = [0] * SENSOR_COUNT

# 每一路当前使用的阈值。
line_thresholds = [0] * SENSOR_COUNT

# PWM 对象，在 init_motors() 中创建。
pwm_m1_in1 = None
pwm_m1_in2 = None
pwm_m2_in1 = None
pwm_m2_in2 = None

# 上一次写入的电机速度。
# 速度没有变化时不重复写 PWM，减少无意义调用。
last_m1_speed = None
last_m2_speed = None

# 四个 PWM 引脚当前 duty。
# 顺序：M1_IN1, M1_IN2, M2_IN1, M2_IN2。
last_pwm_duties = [0, 0, 0, 0]

# 丢线记忆。
# 0：还没有可靠历史方向。
# 1：最近线在最左侧 S1。
# 2：最近线在左中 S2。
# 3：最近线在中间 S3。
# 4：最近线在右中 S4。
# 5：最近线在最右侧 S5。
last_line_region = 0

# 调试用：记录当前二值状态下优先看到黑线的是哪一路。
primary_line_sensor = 0


# ============================================================
# 5. 基础工具函数
# ============================================================

def clamp(value, low, high):
    """
    把 value 限制在 low~high 范围内。
    主要用于速度和 PWM 百分比限幅。
    """
    if value < low:
        return low
    if value > high:
        return high
    return value


def ticks_ms():
    """
    返回当前毫秒计数。
    单独封装后，主逻辑里计时写法更统一。
    """
    return time.ticks_ms()


def ticks_diff(a, b):
    """
    计算两个毫秒计数之间的差值。
    使用 MicroPython 自带函数可处理计数溢出。
    """
    return time.ticks_diff(a, b)


def disable_wifi():
    """
    关闭 ESP32 WiFi，减少 ADC2 干扰。
    如果固件不支持 network 模块，则跳过。
    """
    if network is None:
        return
    try:
        network.WLAN(network.STA_IF).active(False)
        network.WLAN(network.AP_IF).active(False)
    except Exception:
        # 关闭失败不影响主程序运行。
        pass


# ============================================================
# 6. 电机控制
# ============================================================

def init_motors():
    """
    初始化四路 PWM 输出。
    每个电机通道由两个方向引脚控制：
    - 正转时一个引脚输出 PWM，另一个为 0。
    - 反转时两个引脚互换。
    - 停止时两个引脚都为 0。
    """
    global pwm_m1_in1, pwm_m1_in2, pwm_m2_in1, pwm_m2_in2

    pwm_m1_in1 = PWM(Pin(M1_IN1_GPIO, Pin.OUT), freq=PWM_FREQ, duty=0)
    pwm_m1_in2 = PWM(Pin(M1_IN2_GPIO, Pin.OUT), freq=PWM_FREQ, duty=0)
    pwm_m2_in1 = PWM(Pin(M2_IN1_GPIO, Pin.OUT), freq=PWM_FREQ, duty=0)
    pwm_m2_in2 = PWM(Pin(M2_IN2_GPIO, Pin.OUT), freq=PWM_FREQ, duty=0)

    # 初始化完成后立即停车，避免上电瞬间残留输出。
    stop_motors()


def speed_to_duty(speed_percent):
    """
    把 0~100 的速度百分比转换为 ESP32 PWM duty。
    MicroPython ESP32 的 duty 范围通常是 0~1023。
    """
    speed_percent = clamp(abs(speed_percent), 0, 100)
    return int(speed_percent * 1023 / 100)


def set_m1_speed(speed):
    """
    设置 M1 电机通道速度。
    speed > 0：M1_IN1 输出 PWM，M1_IN2 为 0。
    speed < 0：M1_IN1 为 0，M1_IN2 输出 PWM。
    speed = 0：两个方向都为 0。
    """
    global last_m1_speed, last_pwm_duties

    speed = int(clamp(speed, -100, 100))
    if speed == last_m1_speed:
        return
    last_m1_speed = speed

    if speed > 0:
        d1, d2 = speed_to_duty(speed), 0
    elif speed < 0:
        d1, d2 = 0, speed_to_duty(speed)
    else:
        d1, d2 = 0, 0

    pwm_m1_in1.duty(d1)
    pwm_m1_in2.duty(d2)
    last_pwm_duties[0] = d1
    last_pwm_duties[1] = d2


def set_m2_speed(speed):
    """
    设置 M2 电机通道速度。
    speed > 0：M2_IN1 输出 PWM，M2_IN2 为 0。
    speed < 0：M2_IN1 为 0，M2_IN2 输出 PWM。
    speed = 0：两个方向都为 0。
    """
    global last_m2_speed, last_pwm_duties

    speed = int(clamp(speed, -100, 100))
    if speed == last_m2_speed:
        return
    last_m2_speed = speed

    if speed > 0:
        d1, d2 = speed_to_duty(speed), 0
    elif speed < 0:
        d1, d2 = 0, speed_to_duty(speed)
    else:
        d1, d2 = 0, 0

    pwm_m2_in1.duty(d1)
    pwm_m2_in2.duty(d2)
    last_pwm_duties[2] = d1
    last_pwm_duties[3] = d2


def drive_motors(left_speed, right_speed):
    """
    按左右轮速度驱动小车。

    参数：
    - left_speed ：左轮速度，正数前进，负数后退。
    - right_speed：右轮速度，正数前进，负数后退。

    当前硬件映射：
    - 左轮接 M2，直接使用 left_speed。
    - 右轮接 M1，前进方向需要取反，所以写入 -right_speed。

    返回值用于调试打印：
    - left_speed, right_speed, m1_cmd, m2_cmd
    """
    left_speed = int(clamp(left_speed, -MAX_SPEED, MAX_SPEED))
    right_speed = int(clamp(right_speed, -MAX_SPEED, MAX_SPEED))

    set_m2_speed(left_speed)
    set_m1_speed(-right_speed)

    return left_speed, right_speed, -right_speed, left_speed


def stop_motors():
    """
    停止左右两个电机。
    这里只把四路 PWM duty 置 0，不释放 PWM 对象。
    """
    set_m1_speed(0)
    set_m2_speed(0)


def release_hardware():
    """
    退出程序时释放电机 PWM。
    用于 Ctrl+C 或异常退出后，避免电机保持上一状态。
    """
    stop_motors()
    for pwm in (pwm_m1_in1, pwm_m1_in2, pwm_m2_in1, pwm_m2_in2):
        try:
            pwm.deinit()
        except Exception:
            pass


# ============================================================
# 7. 传感器读取与黑线判断
# ============================================================

def init_sensors():
    """
    初始化五路 ADC。
    ATTN_11DB 适合读取接近 0~3.3V 的模拟电压。
    WIDTH_12BIT 表示 ADC 理论范围为 0~4095。
    """
    global adc_channels

    adc_channels = []
    for pin_num in SENSOR_PINS:
        adc = ADC(Pin(pin_num))
        adc.atten(ADC.ATTN_11DB)
        try:
            adc.width(ADC.WIDTH_12BIT)
        except AttributeError:
            pass
        adc_channels.append(adc)


def read_sensors_once():
    """
    读取一次五路 ADC 原始值。
    返回顺序默认是 S1~S5；SENSOR_REVERSED=True 时整体反转。
    """
    values = [adc.read() for adc in adc_channels]
    if SENSOR_REVERSED:
        values.reverse()
    return values


def read_one_sensor_average(index, samples=4):
    """
    读取指定某一路的多次平均值。
    主逻辑不依赖这个函数，保留用于单独检查某一路传感器。
    """
    acc = 0
    for _ in range(samples):
        values = read_sensors_once()
        acc += values[index]
        time.sleep_us(120)
    return acc // samples


def read_all_sensors_average():
    """
    五路 ADC 同时采样并求平均。
    多次平均能降低瞬时噪声。
    结果写入 adc_values 并返回。
    """
    global adc_values

    samples = 4
    acc = [0] * SENSOR_COUNT

    for _ in range(samples):
        values = read_sensors_once()
        for idx in range(SENSOR_COUNT):
            acc[idx] += values[idx]
        time.sleep_us(120)

    adc_values = [v // samples for v in acc]
    return adc_values


def update_thresholds():
    """
    根据白底基线计算每一路阈值。

    黑线 ADC 高时：
    - threshold = white_base + margin
    - ADC > threshold 判为黑线

    黑线 ADC 低时：
    - threshold = white_base - margin
    - ADC < threshold 判为黑线
    """
    global line_thresholds

    for idx in range(SENSOR_COUNT):
        margin = int(white_base[idx] * WHITE_MARGIN_RATIO)
        if margin < MIN_LINE_DELTA:
            margin = MIN_LINE_DELTA

        if BLACK_ADC_HIGH:
            line_thresholds[idx] = white_base[idx] + margin
        else:
            line_thresholds[idx] = white_base[idx] - margin

    return line_thresholds


def calibrate_white_floor():
    """
    启动白底标定。

    AUTO_THRESHOLD=True 时：
    - 采集 WHITE_CAL_MS 毫秒白底 ADC。
    - 计算 white_base 和 line_thresholds。
    - 后续运行中会继续让 white_base 向更像白底的方向小幅更新。

    AUTO_THRESHOLD=False 时：
    - 不采样，直接使用 FIXED_THRESHOLDS。
    """
    global white_base, line_thresholds

    if not AUTO_THRESHOLD:
        line_thresholds = list(FIXED_THRESHOLDS)
        white_base = list(FIXED_THRESHOLDS)
        return

    print("[CAL] 白底标定：采集白底 {} ms".format(WHITE_CAL_MS))
    print("[CAL] 请让五路传感器主要压在白底上，不要压黑线。")

    white_base = [0] * SENSOR_COUNT
    start = ticks_ms()

    while ticks_diff(ticks_ms(), start) < WHITE_CAL_MS:
        values = read_all_sensors_average()
        for idx, value in enumerate(values):
            if BLACK_ADC_HIGH:
                # 黑线 ADC 高，白底 ADC 低。
                # 启动阶段取白底最大值，让阈值略保守，减少白底误判。
                if value > white_base[idx]:
                    white_base[idx] = value
            else:
                # 黑线 ADC 低，白底 ADC 高。
                # 启动阶段取白底最小值，保持阈值方向一致。
                if white_base[idx] == 0 or value < white_base[idx]:
                    white_base[idx] = value
        time.sleep_ms(10)

    update_thresholds()

    print("[CAL] white_base =", white_base)
    print("[CAL] line_thresholds =", line_thresholds,
          "ratio=", WHITE_MARGIN_RATIO,
          "min_delta=", MIN_LINE_DELTA,
          "black_adc_high=", BLACK_ADC_HIGH)


def update_line_state():
    """
    更新五路黑线判断结果。

    输入：
    - 调用 read_all_sensors_average() 得到 adc_values。

    输出：
    - 写入 line_state。
    - line_state[idx] = 1 表示第 idx 路检测到黑线。
    - line_state[idx] = 0 表示第 idx 路没有检测到黑线。
    """
    global line_state, white_base

    read_all_sensors_average()

    if not AUTO_THRESHOLD:
        for idx in range(SENSOR_COUNT):
            if BLACK_ADC_HIGH:
                line_state[idx] = 1 if adc_values[idx] > line_thresholds[idx] else 0
            else:
                line_state[idx] = 1 if adc_values[idx] < line_thresholds[idx] else 0
        return line_state

    # 自动阈值模式下，运行中允许白底基线向更干净的白底方向更新。
    for idx, value in enumerate(adc_values):
        if BLACK_ADC_HIGH:
            if white_base[idx] == 0 or value < white_base[idx]:
                white_base[idx] = value
        else:
            if value > white_base[idx]:
                white_base[idx] = value

    update_thresholds()

    for idx in range(SENSOR_COUNT):
        if BLACK_ADC_HIGH:
            line_state[idx] = 1 if adc_values[idx] > line_thresholds[idx] else 0
        else:
            line_state[idx] = 1 if adc_values[idx] < line_thresholds[idx] else 0

    return line_state


def update_primary_sensor():
    """
    记录当前最靠左的有效黑线传感器编号。
    仅用于 sensor/debug 打印，不参与循迹决策。
    """
    global primary_line_sensor

    if line_state[0] == 1:
        primary_line_sensor = 1
    else:
        if line_state[1] == 1:
            primary_line_sensor = 2
        else:
            if line_state[2] == 1:
                primary_line_sensor = 3
            else:
                if line_state[3] == 1:
                    primary_line_sensor = 4
                else:
                    if line_state[4] == 1:
                        primary_line_sensor = 5
    return primary_line_sensor


def any_sensor_on_line():
    """
    判断当前是否至少有一路检测到黑线。
    返回 1 表示在线，返回 0 表示五路全白/丢线。
    """
    return 1 if (line_state[0] or line_state[1] or line_state[2] or line_state[3] or line_state[4]) else 0


# ============================================================
# 8. 基础二值循迹控制
# ============================================================

def follow_line_step(speed):
    """
    执行一次基础循迹控制。

    控制顺序：
    1. S1 检测到黑线：线在最左侧，强左修正。
    2. S5 检测到黑线：线在最右侧，强右修正。
    3. S4 检测到黑线：轻右修正。
    4. S2 检测到黑线：轻左修正。
    5. S3 检测到黑线：直行。
    6. 五路都没检测到：根据 last_line_region 继续找线。
    """
    global last_line_region

    left_speed = 0
    right_speed = 0

    # 用于保留边缘触发后的短时记忆结构。
    # 这里不会触发停车，只影响 last_line_region 的更新节奏。
    edge_seen_time = 0
    now_time = 0
    memory_delay = 200

    update_line_state()

    if any_sensor_on_line():
        on_line_flag = 1
    else:
        on_line_flag = 0

    if on_line_flag == 1:
        now_time = ticks_ms()

        # 记录最近明显靠边的方向，便于丢线后找回。
        if line_state[0]:
            last_line_region = 1
            edge_seen_time = ticks_ms()
        else:
            if line_state[4]:
                last_line_region = 5
                edge_seen_time = ticks_ms()

        if line_state[0]:
            # S1 压线：车需要向左回线。
            left_speed = 0
            right_speed = speed

        else:
            if line_state[4]:
                # S5 压线：车需要向右回线。
                left_speed = speed
                right_speed = 0

            else:
                if line_state[3]:
                    # S4 压线：轻右修正。
                    left_speed = speed
                    right_speed = speed * INNER_WHEEL_RATIO
                    if ticks_diff(now_time, edge_seen_time) >= memory_delay:
                        last_line_region = 4

                else:
                    if line_state[1]:
                        # S2 压线：轻左修正。
                        left_speed = speed * INNER_WHEEL_RATIO
                        right_speed = speed
                        if ticks_diff(now_time, edge_seen_time) >= memory_delay:
                            last_line_region = 2

                    else:
                        if line_state[2]:
                            # S3 压线：居中直行。
                            left_speed = speed
                            right_speed = speed
                            if ticks_diff(now_time, edge_seen_time) >= memory_delay:
                                last_line_region = 3

                        else:
                            # 理论上不会进入这里；作为瞬时噪声的保底处理。
                            left_speed = 30
                            right_speed = 30

    else:
        # 五路全白/丢线：根据最近一次线的位置找回。
        if last_line_region == 1:
            left_speed = -50
            right_speed = speed
        else:
            if last_line_region == 5:
                left_speed = speed
                right_speed = -50
            else:
                if last_line_region == 2:
                    left_speed = speed * 0.5
                    right_speed = speed
                else:
                    if last_line_region == 4:
                        left_speed = speed
                        right_speed = speed * 0.5
                    else:
                        if last_line_region == 3:
                            left_speed = speed
                            right_speed = speed
                        else:
                            left_speed = 0
                            right_speed = 0

    return drive_motors(left_speed, right_speed)


# ============================================================
# 9. 三种运行模式
# ============================================================

def run_sensor_mode():
    """
    传感器测试模式。
    用途：
    - 检查五路 ADC 是否正常。
    - 检查动态阈值是否合适。
    - 检查黑线二值判断是否正确。
    - 检查左右顺序是否需要 SENSOR_REVERSED=True。
    """
    calibrate_white_floor()
    print("[SENSOR] ADC / TH / LINE / PRIMARY")

    last_print = ticks_ms()

    while True:
        update_line_state()
        update_primary_sensor()

        now = ticks_ms()
        if ticks_diff(now, last_print) >= DEBUG_INTERVAL_MS:
            print("ADC=", adc_values,
                  "| TH=", line_thresholds,
                  "| LINE=", line_state,
                  "| PRIMARY=", primary_line_sensor)
            last_print = now

        time.sleep_ms(CONTROL_INTERVAL_MS)


def run_motor_mode():
    """
    电机测试模式。
    用途：
    - 确认左右轮是否都会转。
    - 确认 drive_motors(BASE_SPEED, BASE_SPEED) 是否对应小车向前。
    - 如果一侧反向，优先检查 drive_motors() 中的左右轮映射。
    """
    print("[MOTOR] 左右轮同速前进测试")
    time.sleep_ms(1000)

    drive_motors(BASE_SPEED, BASE_SPEED)

    while True:
        print("drive_motors({}, {}) | PWM13,15,14,25={}".format(
            BASE_SPEED, BASE_SPEED, last_pwm_duties
        ))
        time.sleep_ms(500)


def run_line_mode():
    """
    基础循迹模式。
    启动流程：
    1. 先做白底标定。
    2. 等待 1 秒，方便把车放稳。
    3. 循环执行 follow_line_step(BASE_SPEED)。
    """
    calibrate_white_floor()
    print("[START] 1 秒后开始基础循迹")
    time.sleep_ms(1000)

    last_print = ticks_ms()

    while True:
        left, right, m1_cmd, m2_cmd = follow_line_step(BASE_SPEED)

        if DEBUG_PRINT:
            update_primary_sensor()
            now = ticks_ms()
            if ticks_diff(now, last_print) >= DEBUG_INTERVAL_MS:
                print("LINE=", line_state,
                      "| ADC=", adc_values,
                      "| PRIMARY=", primary_line_sensor,
                      "| LAST_REGION=", last_line_region,
                      "| L/R=", "{}/{}".format(left, right),
                      "| PWM=", last_pwm_duties)
                last_print = now

        time.sleep_ms(CONTROL_INTERVAL_MS)


# ============================================================
# 10. 程序入口
# ============================================================

def main():
    """
    主入口。
    初始化顺序：
    1. 关闭 WiFi，减少 ADC2 干扰。
    2. 初始化电机 PWM。
    3. 初始化五路 ADC。
    4. 根据 RUN_MODE 进入对应模式。
    5. 退出时释放电机 PWM。
    """
    disable_wifi()
    init_motors()
    init_sensors()
    stop_motors()

    print("")
    print("=" * 60)
    print("ESP32 五路灰度循迹 - 基础二值循迹版")
    print("SENSOR_PINS L->R:", SENSOR_PINS, "reversed=", SENSOR_REVERSED)
    print("RUN_MODE=", RUN_MODE)
    print("BASE_SPEED=", BASE_SPEED, "INNER_WHEEL_RATIO=", INNER_WHEEL_RATIO)
    print("AUTO_THRESHOLD=", AUTO_THRESHOLD,
          "WHITE_MARGIN_RATIO=", WHITE_MARGIN_RATIO,
          "MIN_LINE_DELTA=", MIN_LINE_DELTA)
    print("=" * 60)

    try:
        if RUN_MODE == "sensor":
            run_sensor_mode()
        elif RUN_MODE == "motor":
            run_motor_mode()
        elif RUN_MODE == "line":
            run_line_mode()
        else:
            print("RUN_MODE 只能是 sensor / motor / line")
            stop_motors()
    except KeyboardInterrupt:
        print("[STOP] KeyboardInterrupt")
    finally:
        release_hardware()
        print("[STOP] motors released")


main()
