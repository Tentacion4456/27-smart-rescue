# CanMV K230 场景8类检测
# 运行：CanMV IDE 打开本文件 -> 点“运行”；点“停止”应立即回到终端（打印 stop requested / stopped）
import os, sys, gc, time, json
import ulab.numpy as np
import image
from media.sensor import *
from media.display import *
from machine import UART, FPIOA
from libs.PipeLine import PipeLine
from libs.YOLO import YOLO11

# ===== 可手动调整参数 =====
BLUE_RECOVER_FRAMES = 10        # 连续高置信绿色帧数达到该值后恢复绿色
SAFE_ZONE_COLOR_DIFF = 30       # 安全区中心像素 R-B 差值阈值：>=阈值判红/蓝，用于纠正红蓝安全区混淆
TARGET_GREEN_DIFF = 35          # 绿色目标中心像素主色差阈值（实测绿目标 G-R/G-B 最小值约42/50）
TARGET_BLUE_DIFF = 30           # 蓝色目标中心像素 B-R 阈值（实测蓝目标 B-R 37~62，绿目标 B-R 最大25）
BLUE_DIAG_MAX = 285.3           # CSI0 蓝色框对角线长度上限（较长蓝色目标实测约280.3px +5）
GREEN_DIAG_MAX = 285.3          # CSI0 绿色框对角线长度上限（与蓝色相同）

SENSOR_ID = 0          # 0 = CSI0 接口的摄像头，1 = CSI1；标定按此自动选择

# ---- 与 H743 的通信（UART2：GPIO44=TX -> H743 PE7，GPIO45=RX <- H743 PE8）----
UART_ID = UART.UART2
UART_BAUD = 115200
UART_TX_PIN = 44
UART_RX_PIN = 45
MAX_SEND = 8           # 每帧最多上报 8 个目标
KMODEL = "/sdcard/scene8_yolo11n_320.kmodel"
CALIB_PATH = "/sdcard/calib_csi%d.json" % SENSOR_ID
LABELS = ["green_cube", "black_tetrahedron", "orange_cuboid", "blue_cube",
          "bule_safe_zone_left", "bule_safe_zone_right", "red_safe_zone_left", "red_safe_zone_right"]
MODEL_INPUT = [320, 320]
RGB888P_SIZE = [640, 360]
CONF_THRESH = 0.30
NMS_THRESH = 0.45
MAX_BOXES = 50

# 仅用于 OSD 显示的颜色（RGB），不影响检测和串口上报
CLASS_COLORS = [
    (0, 255, 0),        # 0 green_cube：绿色
    (0, 0, 0),          # 1 black_tetrahedron：黑色
    (255, 165, 0),      # 2 orange_cuboid：橙色
    (0, 0, 255),        # 3 blue_cube：普通蓝色
    (80, 180, 255),     # 4 bule_safe_zone_left：浅蓝色
    (0, 0, 128),        # 5 bule_safe_zone_right：深蓝色
    (255, 120, 120),    # 6 red_safe_zone_left：浅红色
    (128, 0, 0),        # 7 red_safe_zone_right：深红色
]
CONF_SIZE = 16
NAME_SIZE = 24
SAFE_ZONE_CLS_MIN = 4

# 目标类别（0~3）置信度过滤与蓝色纠正规则；安全区（4~7）保持原样
TARGET_CLS_MAX = 4
CSI0_GREEN_MIN = 0.88       # 四目标场景实测：真绿最低约0.90，蓝伪装绿色最高约0.85
CSI0_OTHER_MIN = 0.92       # 黑色/橙色最低置信度
CSI0_BLUE_MIN = 0.35        # 蓝色最低置信度
CSI0_BLUE_MAX = 0.97
CSI1_TARGET_MIN = 0.84
BLUE_TRACK_MS = 1500            # 蓝色跟踪记忆有效期 ms
BLUE_TRACK_MIN_HITS = 2         # 至少确认蓝色帧数
BLUE_MATCH_IOU = 0.45           # 与蓝色跟踪框的 IoU 匹配阈值（必须同时满足）
BLUE_MATCH_DIST_RATIO = 0.30    # 中心距离匹配阈值（相对最小边尺寸）
BLUE_MATCH_MIN_DIST = 15.0      # 中心距离匹配最小阈值（像素）
BLUE_MATCH_MAX_DIST = 45.0      # 中心距离匹配最大阈值（防止匹配到相邻目标）
_blue_tracks = []               # [x,y,w,h,last_blue_ms,hits,green_streak,matched_green]


def get_class_color(cid):
    try:
        cid = int(cid)
        if 0 <= cid < len(CLASS_COLORS):
            return CLASS_COLORS[cid]
    except Exception:
        pass
    return (255, 255, 255)


def draw_detections(res, img, ds):
    """只负责 IDE/OSD 显示：按类别上色，四角标置信度，保留类别名。"""
    img.clear()
    if not res or len(res) < 3:
        return
    boxes = res[0]
    ids = res[1]
    scores = res[2]
    sw = ds[0]
    sh = ds[1]
    name_size = NAME_SIZE
    for i in range(len(boxes)):
        x, y, w, h = [int(round(float(v))) for v in boxes[i]]
        cid = int(ids[i])
        try:
            conf = float(scores[i])
        except Exception:
            conf = 0.0
        color = get_class_color(cid)
        img.draw_rectangle(x, y, w, h, color=color, thickness=4)

        # 只在类别名旁边显示一个置信度，颜色与框相同；
        # 安全区（类别 4~7）的类别名放在框下方，其他目标放在框上方。
        name = LABELS[cid] if 0 <= cid < len(LABELS) else str(cid)
        label = "%s %.3f" % (name, conf)
        if SAFE_ZONE_CLS_MIN <= cid < len(LABELS):
            ny = y + h + 4
            if ny > sh - name_size:
                ny = sh - name_size
        else:
            ny = y - name_size - 8
            if ny < 0:
                ny = 0
        nx = x if x >= 0 else 0
        lw = int(name_size * 0.6 * len(label))
        if nx > sw - lw:
            nx = sw - lw
        if nx < 0:
            nx = 0
        img.draw_string_advanced(nx, ny, name_size, label, color=color)


def _box_iou(a, b):
    ax = float(a[0])
    ay = float(a[1])
    aw = float(a[2])
    ah = float(a[3])
    bx = float(b[0])
    by = float(b[1])
    bw = float(b[2])
    bh = float(b[3])
    ix1 = ax if ax > bx else bx
    iy1 = ay if ay > by else by
    ax2 = ax + aw
    ay2 = ay + ah
    bx2 = bx + bw
    by2 = by + bh
    ix2 = ax2 if ax2 < bx2 else bx2
    iy2 = ay2 if ay2 < by2 else by2
    iw = ix2 - ix1
    ih = iy2 - iy1
    if iw <= 0.0 or ih <= 0.0:
        return 0.0
    inter = iw * ih
    union = aw * ah + bw * bh - inter
    if union <= 0.0:
        return 0.0
    return inter / union


def _same_blue_box(box, rec):
    # 必须同时满足高 IoU 和很近的中心距离，避免把相邻的绿色目标当成同一个蓝色
    if _box_iou(box, rec) < BLUE_MATCH_IOU:
        return False
    acx = float(box[0]) + float(box[2]) * 0.5
    acy = float(box[1]) + float(box[3]) * 0.5
    rcx = rec[0] + rec[2] * 0.5
    rcy = rec[1] + rec[3] * 0.5
    dx = acx - rcx
    dy = acy - rcy
    aw = float(box[2])
    ah = float(box[3])
    rw = rec[2]
    rh = rec[3]
    s = aw if aw < ah else ah
    if rw < s:
        s = rw
    if rh < s:
        s = rh
    lim = s * BLUE_MATCH_DIST_RATIO
    if lim < BLUE_MATCH_MIN_DIST:
        lim = BLUE_MATCH_MIN_DIST
    if lim > BLUE_MATCH_MAX_DIST:
        lim = BLUE_MATCH_MAX_DIST
    return (dx * dx + dy * dy) <= (lim * lim)


def _prune_blue_tracks(now):
    i = 0
    while i < len(_blue_tracks):
        if time.ticks_diff(now, _blue_tracks[i][4]) > BLUE_TRACK_MS:
            _blue_tracks.pop(i)
        else:
            i += 1
    while len(_blue_tracks) > 8:
        _blue_tracks.pop(0)


def _find_blue_track(box, now):
    for rec in _blue_tracks:
        if rec[5] >= BLUE_TRACK_MIN_HITS and time.ticks_diff(now, rec[4]) <= BLUE_TRACK_MS:
            if _same_blue_box(box, rec):
                return rec
    return None


def _update_blue_track(box, now):
    for rec in _blue_tracks:
        if _same_blue_box(box, rec):
            rec[0] = float(box[0])
            rec[1] = float(box[1])
            rec[2] = float(box[2])
            rec[3] = float(box[3])
            rec[4] = now
            rec[5] += 1
            return
    _blue_tracks.append([float(box[0]), float(box[1]),
                         float(box[2]), float(box[3]), now, 1, 0, 0])


def _sample_center_rgb(img, box, ds):
    """取检测框正中央 1 个像素的 RGB（img 为 RGB888P 的 CHW ndarray）。"""
    try:
        x, y, w, h = [float(v) for v in box]
        sx = RGB888P_SIZE[0] / float(ds[0])
        sy = RGB888P_SIZE[1] / float(ds[1])
        px = int(round((x + w * 0.5) * sx))
        py = int(round((y + h * 0.5) * sy))
        iw = int(RGB888P_SIZE[0])
        ih = int(RGB888P_SIZE[1])
        if px < 0:
            px = 0
        elif px >= iw:
            px = iw - 1
        if py < 0:
            py = 0
        elif py >= ih:
            py = ih - 1
        try:
            return int(img[0, py, px]), int(img[1, py, px]), int(img[2, py, px])
        except Exception:
            return int(img[py, px, 0]), int(img[py, px, 1]), int(img[py, px, 2])
    except Exception:
        return None


def _correct_safe_zone_id(cid, r, b):
    """按中心像素颜色纠正红/蓝安全区类别，保留原来的左/右区。"""
    is_left = (cid == 4 or cid == 6)
    if r - b >= SAFE_ZONE_COLOR_DIFF:
        return 6 if is_left else 7
    if b - r >= SAFE_ZONE_COLOR_DIFF:
        return 4 if is_left else 5
    return cid


def _classify_blue_green(r, g, b):
    """按中心像素判断蓝/绿目标；都不满足返回 -1，保留原追踪/模型结果。"""
    if g - r >= TARGET_GREEN_DIFF and g - b >= TARGET_GREEN_DIFF:
        return 0
    if b - r >= TARGET_BLUE_DIFF:
        return 3
    return -1


def filter_detections(res, img=None, ds=None):
    """按 CSI0/CSI1 的置信度表现过滤目标框，并用蓝色空间跟踪纠正蓝绿闪烁。
    目标类别 0~3 按置信度规则处理；安全区 4~7 额外取框中心像素纠正红/蓝类别。"""
    if not res or len(res) < 3:
        return res
    boxes = res[0]
    ids = res[1]
    scores = res[2]
    if len(boxes) == 0:
        return res
    if SENSOR_ID == 0:
        now = time.ticks_ms()
        _prune_blue_tracks(now)
        for _rec in _blue_tracks:
            _rec[7] = 0
    else:
        now = 0

    out_boxes = []
    out_ids = []
    out_scores = []
    for i in range(len(boxes)):
        box = boxes[i]
        cid = int(ids[i])
        conf = float(scores[i])
        ncid = cid
        keep = True
        corrected_by_track = False

        if SENSOR_ID == 0:
            if cid <= 3:
                if cid == 0:
                    if conf < CSI0_GREEN_MIN:
                        # 置信度 <0.88 的绿色：按蓝色误识别纠正
                        ncid = 3
                    else:
                        _rec = _find_blue_track(box, now)
                        if _rec is not None:
                            _rec[6] += 1
                            _rec[7] = 1
                            if _rec[6] < BLUE_RECOVER_FRAMES:
                                # 高置信绿色与蓝色轨迹短暂重合：按蓝绿闪烁纠正
                                ncid = 3
                                corrected_by_track = True
                            # 连续高置信绿色帧数达到 BLUE_RECOVER_FRAMES 后恢复为绿色
                elif cid == 1 or cid == 2:
                    # 黑/橙低于 0.92 剔除
                    if conf < CSI0_OTHER_MIN:
                        keep = False
                if ncid == 3:
                    if corrected_by_track:
                        # 跟踪纠正的蓝色不再按原始蓝色上限 0.97 剔除
                        if conf < CSI0_BLUE_MIN:
                            keep = False
                    else:
                        if conf < CSI0_BLUE_MIN or conf > CSI0_BLUE_MAX:
                            keep = False
        else:
            # CSI1：绿/蓝/黑/橙置信度均 >=0.84，低于 0.84 剔除
            if cid <= 3 and conf < CSI1_TARGET_MIN:
                keep = False

        if keep and SAFE_ZONE_CLS_MIN <= ncid < len(LABELS) and img is not None and ds is not None:
            rgb = _sample_center_rgb(img, box, ds)
            if rgb is not None:
                ncid = _correct_safe_zone_id(ncid, rgb[0], rgb[2])
        elif keep and (ncid == 0 or ncid == 3) and img is not None and ds is not None:
            # 只对绿色/蓝色目标做中心像素蓝绿检测；其他类别不做
            rgb = _sample_center_rgb(img, box, ds)
            if rgb is not None:
                pix_cls = _classify_blue_green(rgb[0], rgb[1], rgb[2])
                if pix_cls >= 0:
                    ncid = pix_cls

        if keep and SENSOR_ID == 0 and (ncid == 0 or ncid == 3):
            _bw = float(box[2])
            _bh = float(box[3])
            _diag = (_bw * _bw + _bh * _bh) ** 0.5
            if ncid == 3:
                if _diag > BLUE_DIAG_MAX:
                    keep = False
            elif _diag > GREEN_DIAG_MAX:
                keep = False

        if keep:
            out_boxes.append(box)
            out_ids.append(ncid)
            out_scores.append(conf)
            if SENSOR_ID == 0 and ncid == 3 and not corrected_by_track:
                _update_blue_track(box, now)
    if SENSOR_ID == 0:
        for _rec in _blue_tracks:
            if _rec[7] == 0:
                _rec[6] = 0
    return [out_boxes, out_ids, out_scores]


def load_calib():
    """读取地面标定：K、dist、H、ground_offset_mm。"""
    try:
        src = open(CALIB_PATH, "r")
        calib = json.load(src)
        src.close()
        vrange = calib.get("valid_range_mm", [0, 800])
        return {
            "K": calib["K"],
            "dist": calib["dist"],
            "H": calib["H"],
            "off": float(calib.get("ground_offset_mm", 33.0)),
            "min_mm": float(vrange[0]),
            "max_mm": float(vrange[1]),
        }
    except Exception as e:
        print("calib load failed:", e)
        return None


def undistort_point(u, v, cal):
    """去畸变：把原始像素坐标映射到理想针孔坐标（与 PC 端 P=K 一致）。"""
    K = cal["K"]
    d = cal["dist"]
    fx = K[0][0]
    fy = K[1][1]
    cx = K[0][2]
    cy = K[1][2]
    k1 = d[0]
    k2 = d[1]
    p1 = d[2]
    p2 = d[3]
    k3 = d[4]
    xd = (u - cx) / fx
    yd = (v - cy) / fy
    x = xd
    y = yd
    for _ in range(8):
        r2 = x * x + y * y
        r4 = r2 * r2
        rad = 1.0 + k1 * r2 + k2 * r4 + k3 * r4 * r2
        dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
        dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
        x = (xd - dx) / rad
        y = (yd - dy) / rad
    return fx * x + cx, fy * y + cy


def pixel_to_ground(u, v, cal):
    """像素 -> 地面坐标（原点在车头中轴线，+Y 向前，+X 向右，单位 mm）。"""
    u2, v2 = undistort_point(u, v, cal)
    H = cal["H"]
    w = H[2][0] * u2 + H[2][1] * v2 + H[2][2]
    if abs(w) < 1e-9:
        return None
    X = (H[0][0] * u2 + H[0][1] * v2 + H[0][2]) / w
    Y = (H[1][0] * u2 + H[1][1] * v2 + H[1][2]) / w + cal["off"]
    return X, Y


def uart_init():
    fpioa = FPIOA()
    fpioa.set_function(UART_TX_PIN, FPIOA.UART2_TXD)
    fpioa.set_function(UART_RX_PIN, FPIOA.UART2_RXD)
    return UART(UART_ID, baudrate=UART_BAUD, bits=UART.EIGHTBITS,
                parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)


def _u16(val):
    if val < 0:
        val = 0
    elif val > 65535:
        val = 65535
    return bytes((val & 0xFF, (val >> 8) & 0xFF))


def send_boxes(uart, res, ds):
    """每帧把目标“底边中点”的像素坐标发给 H743。
    帧格式：AA 55 | len(2+5n) | cam | n | [cls xL xH yL yH] × n | xor
    cam：0=CSI0，1=CSI1（H743 按该字节选择对应摄像头标定）
    cls：0 green_cube / 1 black_tetrahedron / 2 orange_cuboid / 3 blue_cube /
         4 blue_safe_zone_left / 5 blue_safe_zone_right /
         6 red_safe_zone_left / 7 red_safe_zone_right
    x,y：当前摄像头 640x360 像素坐标（0~999，小端 uint16）"""
    body = bytearray([SENSOR_ID & 0xFF, 0])
    n = 0
    if res and len(res) >= 3:
        boxes = res[0]
        ids = res[1]
        sx = RGB888P_SIZE[0] / ds[0]
        sy = RGB888P_SIZE[1] / ds[1]
        cnt = len(boxes)
        while n < cnt and n < MAX_SEND:
            x, y, w, h = [float(v) for v in boxes[n]]
            body += bytes((int(ids[n]) & 0xFF,))
            body += _u16(int((x + w * 0.5) * sx))
            body += _u16(int((y + h) * sy))
            n += 1
    body[1] = n

    frame = b"\xAA\x55" + bytes((len(body),)) + bytes(body)
    chk = 0
    for b in frame[2:]:
        chk ^= b
    uart.write(frame + bytes((chk,)))
    return n


class CameraRig:
    """单摄像头上下文：同一时刻只创建/运行一路摄像头。
    切换时先完整关闭旧摄像头（停止 sensor、释放显示与模型），再打开新摄像头。"""

    def __init__(self, sensor_id):
        self.sensor_id = sensor_id
        self.sensor = None
        self.pl = None
        self.yolo = None
        self.ds = [800, 480]
        self.cal = None

    def open(self):
        global SENSOR_ID, CALIB_PATH
        SENSOR_ID = self.sensor_id
        CALIB_PATH = "/sdcard/calib_csi%d.json" % self.sensor_id
        print("opening CSI%d ..." % self.sensor_id)
        self.sensor = Sensor(id=self.sensor_id)
        self.pl = PipeLine(rgb888p_size=RGB888P_SIZE, display_mode="lcd")
        self.pl.create(sensor=self.sensor)
        self.ds = self.pl.get_display_size()
        print("[1/3] pipeline ready, CSI%d, display" % self.sensor_id, self.ds)

        self.yolo = YOLO11(task_type="detect", mode="video", kmodel_path=KMODEL, labels=LABELS,
                           rgb888p_size=RGB888P_SIZE, model_input_size=MODEL_INPUT, display_size=self.ds,
                           conf_thresh=CONF_THRESH, nms_thresh=NMS_THRESH, max_boxes_num=MAX_BOXES, debug_mode=0)
        self.yolo.config_preprocess()

        for _ in range(50):
            try:
                self.pl.get_frame()
                break
            except Exception:
                time.sleep_ms(100)
        print("[2/3] model ready, [3/3] first frame ok")

        self.cal = load_calib()
        print("calib:", CALIB_PATH, "ok" if self.cal is not None else "missing (no distance)")

    def close(self):
        print("stopping: sensor CSI%d ..." % self.sensor_id)
        try:
            self.pl.sensor.stop()
        except Exception as e:
            print("  sensor.stop:", e)
        print("stopping: display ...")
        try:
            Display.deinit()
        except Exception as e:
            print("  Display.deinit:", e)
        print("stopping: model ...")
        try:
            del self.yolo.kpu
        except Exception as e:
            print("  del kpu:", e)
        try:
            del self.yolo.ai2d
        except Exception:
            pass
        self.yolo = None
        self.pl = None
        self.sensor = None
        gc.collect()
        time.sleep_ms(200)

    def switch_to(self, sensor_id):
        """加速切换：先停旧 sensor，再只重建采集通道；保留已初始化的
        Display 和已加载的 YOLO 模型，不再重新加载 kmodel。"""
        global SENSOR_ID, CALIB_PATH
        if self.sensor_id == sensor_id:
            return self
        t0 = time.ticks_ms()
        print("switch camera(fast): CSI%d -> CSI%d" % (self.sensor_id, sensor_id))
        try:
            if self.sensor is not None:
                self.sensor.stop()
        except Exception as e:
            print("  sensor.stop:", e)
        t1 = time.ticks_ms()

        sensor = Sensor(id=sensor_id)
        sensor.reset()
        sensor.set_framesize(w=self.ds[0], h=self.ds[1], chn=CAM_CHN_ID_0)
        sensor.set_pixformat(Sensor.YUV420SP, chn=CAM_CHN_ID_0)
        sensor.set_framesize(w=RGB888P_SIZE[0], h=RGB888P_SIZE[1], chn=CAM_CHN_ID_2)
        sensor.set_pixformat(Sensor.RGBP888, chn=CAM_CHN_ID_2)
        osd_img = image.Image(self.ds[0], self.ds[1], image.ARGB8888)
        binfo = sensor.bind_info(x=0, y=0, chn=CAM_CHN_ID_0)
        Display.bind_layer(**binfo, layer=Display.LAYER_VIDEO1)
        sensor.run()

        self.sensor = sensor
        self.pl.sensor = sensor
        self.pl.osd_img = osd_img
        for _ in range(50):
            try:
                self.pl.get_frame()
                break
            except Exception:
                time.sleep_ms(20)

        self.sensor_id = sensor_id
        SENSOR_ID = sensor_id
        CALIB_PATH = "/sdcard/calib_csi%d.json" % sensor_id
        self.cal = load_calib()
        t2 = time.ticks_ms()
        print("fast switch done: CSI%d stop=%dms stream=%dms total=%dms"
              % (sensor_id, time.ticks_diff(t1, t0), time.ticks_diff(t2, t1), time.ticks_diff(t2, t0)))
        return self


def uart_read_all(uart):
    try:
        if uart is not None and uart.any():
            return uart.read()
    except Exception:
        pass
    return None


def main():
    # 1) 摄像头管线（初始 CSI0；收到 H743 的 'S' 命令后切到 CSI1）
    rig = CameraRig(SENSOR_ID)
    rig.open()
    pl = rig.pl
    yolo = rig.yolo
    ds = rig.ds
    cal = rig.cal

    # 2) 串口：把目标像素坐标发给 H743，并接收摄像头切换命令
    try:
        uart = uart_init()
        print("uart ready: UART2 %d bps, TX=GPIO%d, RX=GPIO%d" % (UART_BAUD, UART_TX_PIN, UART_RX_PIN))
    except Exception as e:
        uart = None
        print("uart init failed:", e)

    print("running... press STOP in IDE to quit")

    fps = 0.0
    frames = 0
    t_last = time.ticks_ms()
    dets = []
    tx_frames = 0
    tx_targets = 0
    tx_tick = time.ticks_ms()
    try:
        while True:
            os.exitpoint()                     # 停止请求检查点

            # 读取 H743 发来的命令：'S' = 切到 CSI1，'R' = 切回 CSI0
            if uart:
                try:
                    data = uart_read_all(uart)
                    if data:
                        want_cam = -1
                        for b in data:
                            if b == 0x53:      # 'S'
                                want_cam = 1
                            elif b == 0x52:    # 'R'
                                want_cam = 0
                        if want_cam >= 0 and rig.sensor_id != want_cam:
                            rig = rig.switch_to(want_cam)
                            pl = rig.pl
                            yolo = rig.yolo
                            ds = rig.ds
                            cal = rig.cal
                            print("camera switched to CSI%d" % rig.sensor_id)
                except Exception as e:
                    print("uart cmd error:", e)

            img = pl.get_frame()
            res = yolo.run(img)
            res = filter_detections(res, img, ds)
            draw_detections(res, pl.osd_img, ds)

            # 每个目标：底边中点 -> 地面坐标
            dets = []
            if cal is not None and res and len(res) >= 3:
                boxes = res[0]
                ids = res[1]
                sx = RGB888P_SIZE[0] / ds[0]
                sy = RGB888P_SIZE[1] / ds[1]
                cnt = len(boxes)
                if cnt > MAX_SEND:
                    cnt = MAX_SEND
                for i in range(cnt):
                    x, y, w, h = [float(v) for v in boxes[i]]
                    u = (x + w * 0.5) * sx
                    v = (y + h) * sy
                    g = pixel_to_ground(u, v, cal)
                    if g is None:
                        continue
                    X, Y = g
                    if Y < cal["min_mm"] or Y > cal["max_mm"]:
                        continue
                    D = (X * X + Y * Y) ** 0.5
                    dets.append((ids[i], X, Y, D))
                    gy = int(y + h) + 2
                    cid_i = int(ids[i])
                    if SAFE_ZONE_CLS_MIN <= cid_i < len(LABELS):
                        # 安全区的类别名移到了框下方，坐标信息再往下排一行
                        gy = int(y + h) + 4 + NAME_SIZE + 2
                    if gy > ds[1] - CONF_SIZE:
                        gy = ds[1] - CONF_SIZE
                    pl.osd_img.draw_string_advanced(
                        int(x) + 2, gy, CONF_SIZE,
                        "%.0f,%.0f D%.0f" % (X, Y, D),
                        color=get_class_color(ids[i]))

            # 上报坐标
            if uart:
                try:
                    tx_targets = send_boxes(uart, res, ds)
                    tx_frames += 1
                except Exception as e:
                    print("uart send error:", e)

            frames += 1
            now = time.ticks_ms()
            dt = time.ticks_diff(now, t_last)
            if dt >= 1000:
                fps = frames * 1000.0 / dt
                frames = 0
                t_last = now
                if dets:
                    for (ci, X, Y, D) in dets:
                        print("%s X=%.0f Y=%.0f D=%.0f"
                              % (LABELS[ci], X, Y, D))

            if time.ticks_diff(now, tx_tick) >= 5000:
                tx_tick = now
                if uart:
                    print("TX frames=%d last_targets=%d" % (tx_frames, tx_targets))
                else:
                    print("UART 未初始化，未发送")
            pl.osd_img.draw_string_advanced(8, 6, 32, "FPS: %.1f" % fps, color=(255, 255, 0))
            os.exitpoint()
            pl.show_image()
            gc.collect()
    except KeyboardInterrupt:
        print("stop requested")
    except Exception as e:
        print("runtime error:")
        sys.print_exception(e)
    finally:
        try:
            rig.close()
        except Exception as e:
            print("  close error:", e)
        print("stopped")


if __name__ == "__main__":
    main()
