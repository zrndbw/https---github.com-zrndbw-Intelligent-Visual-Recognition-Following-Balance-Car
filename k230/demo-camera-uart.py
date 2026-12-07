"""
实验名称：字母检测(A~F) + 串口上报给 STM32（基于在线训练 YOLO11 模型）
实验平台：01Studio CanMV K230
说明：
    1. 相机/模型/显示部分沿用官方 demo-camera.py，未做改动；
    2. 新增：从 yolo.run() 的结果里挑出最佳框 -> 算相对画面中心的偏差 -> 从 UART1 发给 STM32；
    3. 新增：接收 STM32 下发的"目标字母"命令，之后只上报被指定的那个字母；
    4. 屏幕上会画出画面中心十字、被选中框的中心点、当前目标字母、实时 dx/dy 和 FPS。

串口协议（与 STM32 端 Vision_RxByte 对应）：
    上行 K230 -> STM32，7 字节：
        AA 55 | letter | dxH dxL | dyH dyL
        letter = 0      没找到目标（此时 dx/dy 都为 0）
        letter = 1..6   找到 A..F
        dx/dy = 目标框中心 - 画面中心，int16 大端；向右为正、向下为正
    下行 STM32 -> K230，2 字节：
        5A | letter
        letter = 0      不限字母（上报画面里置信度最高的那个）
        letter = 1..6   只上报这个字母

接线：
    K230 GPIO3 (UART1_TXD) -> STM32 PB11 (USART3_RX)
    K230 GPIO4 (UART1_RXD) -> STM32 PB10 (USART3_TX)
    GND 必须共地；K230 用独立 5V 供电，不要从 STM32 板上取电
"""

from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11
from libs.Utils import *
from media.sensor import *
from machine import UART, FPIOA
import os, sys, gc
import ulab.numpy as np
import image
import time

# ==================== 1. 模型与显示（与官方 demo 一致） ====================
kmodel_path = "/sdcard/yolo11n_det_320.kmodel"
labels = {0: 'A', 1: 'B', 2: 'C', 3: 'D', 4: 'E', 5: 'F'}
model_input_size = [320, 320]

display = "lcd3_5"          # "hdmi" / "lcd3_5" / "lcd2_4"

if display == "hdmi":
    display_mode = "hdmi"
    display_size = [1920, 1080]
elif display == "lcd3_5":
    display_mode = "st7701"
    display_size = [800, 480]
elif display == "lcd2_4":
    display_mode = "st7701"
    display_size = [640, 480]

rgb888p_size = [640, 360]

pl = PipeLine(
    rgb888p_size=rgb888p_size, display_size=display_size, display_mode=display_mode
)

if display == "lcd2_4":
    pl.create(sensor=Sensor(id=2, width=1280, height=960))
else:
    pl.create(sensor=Sensor(id=2, width=1920, height=1080))

# 注意：这里必须用 pl.get_display_size() 得到的真实尺寸。
# YOLO11 在 mode="video" 下会把检测框换算到 display_size 坐标系，
# 也就是说 res[0] 里的 x/y/w/h 是"屏幕像素"，不是 640x360 的像素。
DISP_W, DISP_H = pl.get_display_size()
CX = DISP_W // 2
CY = DISP_H // 2

yolo = YOLO11(
    task_type="detect",
    mode="video",
    kmodel_path=kmodel_path,
    labels=labels,
    rgb888p_size=rgb888p_size,
    model_input_size=model_input_size,
    display_size=[DISP_W, DISP_H],
    conf_thresh=0.6,
    nms_thresh=0.45,
    max_boxes_num=50,
    debug_mode=0,
)
yolo.config_preprocess()

# ==================== 2. 串口 ====================
USE_UART = True             # 先单独验证识别时可以先改成 False，不影响出图
UART_TXD_PIN = 3
UART_RXD_PIN = 4
UART_BAUD = 115200

fpioa = FPIOA()
fpioa.set_function(UART_TXD_PIN, FPIOA.UART1_TXD)
fpioa.set_function(UART_RXD_PIN, FPIOA.UART1_RXD)
uart = UART(UART.UART1, UART_BAUD)

# ==================== 3. 可调参数 ====================
MIN_BOX_SIZE = 12       # 框宽或高小于这个像素数就丢弃：太小的框是远处误检，宁可漏也不要乱瞄
DX_ALPHA = 0.5          # 偏差平滑系数：新值的权重。1.0=不平滑（抖），越小越稳但越滞后
DEBUG_PRINT = True      # 每 30 帧往 IDE 打一行，正式跑的时候可以关掉省时间

# ==================== 4. 运行状态 ====================
target_letter = 0       # 0=不限，1..6=A..F（由 STM32 下发）
cmd_wait = False        # 下行解析状态：刚收到 0x5A，等下一个字节
last_letter = 0         # 上一帧识别到的字母，用来判断是否换了目标
sdx = 0.0               # 平滑后的 dx
sdy = 0.0               # 平滑后的 dy
frame_id = 0


# ==================== 5. 工具函数 ====================
def handle_cmd():
    """非阻塞读 STM32 的下行命令。绝对不能阻塞，否则视频流会卡住。"""
    global target_letter, cmd_wait
    n = uart.any()
    if n == 0:
        return
    buf = uart.read(n)
    if not buf:
        return
    for b in buf:
        b = b & 0xFF
        if cmd_wait:
            cmd_wait = False
            target_letter = b if b <= 6 else 0
        elif b == 0x5A:
            cmd_wait = True


def pick(res):
    """从检测结果里挑一个框，返回 (letter, dx, dy, score)；没找到返回 None。

    res 的结构（由 libs/YOLO.py 的 detect 分支决定，已核对源码）：
        res[0] = 框列表，每个是 [x, y, w, h]，x/y 是左上角，display 坐标
        res[1] = 类别 id 列表，0..5 对应 A..F
        res[2] = 置信度列表
    """
    if not res or len(res[0]) == 0:
        return None

    boxes = res[0]
    ids = res[1]
    scores = res[2]

    best = -1
    best_score = 0.0

    for i in range(len(boxes)):
        cid = int(ids[i])
        # 指定了目标字母时，其它字母直接跳过
        if target_letter != 0 and (cid + 1) != target_letter:
            continue
        w = float(boxes[i][2])
        h = float(boxes[i][3])
        if w < MIN_BOX_SIZE or h < MIN_BOX_SIZE:
            continue
        sc = float(scores[i])
        if sc > best_score:
            best_score = sc
            best = i

    if best < 0:
        return None

    x = float(boxes[best][0])
    y = float(boxes[best][1])
    w = float(boxes[best][2])
    h = float(boxes[best][3])
    center_x = int(x + w * 0.5)
    center_y = int(y + h * 0.5)

    return (int(ids[best]) + 1, center_x - CX, center_y - CY, best_score, center_x, center_y)


def send_frame(letter, dx, dy):
    """按协议发一帧。发之前先把 dx/dy 限幅到 int16，防止异常值把云台打死。"""
    if dx > 32767:
        dx = 32767
    elif dx < -32768:
        dx = -32768
    if dy > 32767:
        dy = 32767
    elif dy < -32768:
        dy = -32768
    dx = int(dx) & 0xFFFF
    dy = int(dy) & 0xFFFF
    uart.write(bytearray([
        0xAA, 0x55,
        letter & 0xFF,
        (dx >> 8) & 0xFF, dx & 0xFF,
        (dy >> 8) & 0xFF, dy & 0xFF,
    ]))


def draw_hud(det, fps):
    """在 OSD 上叠加固定信息。注意必须在 yolo.draw_result() 之后画，否则会被清掉。"""
    img = pl.osd_img

    # 画面中心：这是"瞄准点应该所在的位置"
    img.draw_cross(CX, CY, color=(0, 255, 0), size=14, thickness=2)

    # 当前目标字母：* 表示不限
    if target_letter == 0:
        tip = "T:*"
    else:
        tip = "T:" + labels[target_letter - 1]
    img.draw_string_advanced(8, 6, 24, tip, color=(0, 255, 255))

    if det:
        letter, dx, dy, sc, ccx, ccy = det
        # 被选中的那个框，用青色十字标出它的中心（云台实际在瞄的点）
        img.draw_cross(ccx, ccy, color=(0, 255, 255), size=10, thickness=2)
        img.draw_string_advanced(
            8, 36, 24,
            "%s dx:%d dy:%d" % (labels[letter - 1], dx, dy),
            color=(0, 255, 0)
        )
        img.draw_string_advanced(8, 66, 24, "%.2f" % sc, color=(0, 255, 0))
    else:
        img.draw_string_advanced(8, 36, 24, "LOST", color=(255, 0, 0))

    img.draw_string_advanced(8, DISP_H - 32, 24, "FPS:%.1f" % fps, color=(255, 255, 0))


# ==================== 6. 主循环 ====================
clock = time.clock()

while True:
    clock.tick()

    img = pl.get_frame()

    if USE_UART:
        handle_cmd()

    res = yolo.run(img)
    det = pick(res)

    # 平滑与状态维护
    if det:
        letter, rdx, rdy, sc, ccx, ccy = det
        if letter != last_letter:
            # 换了目标：不做平滑，直接跳到新值，否则会先往旧目标方向甩一下
            sdx = float(rdx)
            sdy = float(rdy)
            last_letter = letter
        else:
            sdx += (rdx - sdx) * DX_ALPHA
            sdy += (rdy - sdy) * DX_ALPHA
    else:
        last_letter = 0

    # 先画，再叠加 HUD
    yolo.draw_result(res, pl.osd_img)
    fps = clock.fps()
    draw_hud(det, fps)
    pl.show_image()

    # 发送
    if USE_UART:
        if det:
            send_frame(letter, int(round(sdx)), int(round(sdy)))
        else:
            send_frame(0, 0, 0)

    if DEBUG_PRINT and (frame_id % 30 == 0):
        if det:
            print("frame %d  T:%d  L:%s  dx:%d dy:%d  sc:%.2f  fps:%.1f"
                  % (frame_id, target_letter, labels[letter - 1],
                     int(round(sdx)), int(round(sdy)), sc, fps))
        else:
            print("frame %d  T:%d  LOST  fps:%.1f" % (frame_id, target_letter, fps))

    frame_id += 1

    if frame_id % 10 == 0:
        gc.collect()

yolo.deinit()
pl.destroy()
