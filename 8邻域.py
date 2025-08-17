import time, os, sys, _thread, math

from media.sensor   import *
from media.display  import *
from media.media    import *

from ybUtils.YbUart import YbUart

sensor_id = 2
sensor    = None

picture_width  = 400
picture_height = 240

DEAL_IMAGE_W   = 400
DEAL_IMAGE_H   = 240

DISPLAY_HEIGHT = 240
DISPLAY_WIDTH  = 400

# 八邻域方向偏移（左、左上、上、右上、右、右下、下、左下）
seeds_l = [(-1,0), (-1,-1), (0,-1), (1,-1), (1,0), (1,1), (0,1), (-1,1)]
seeds_r = [(1,0), (1,-1), (0,-1), (-1,-1), (-1,0), (-1,1), (0,1), (1,1)]

# 全局存储
Left_Line   = [0] * DEAL_IMAGE_H
Right_Line  = [0] * DEAL_IMAGE_H
Center_Line = [0] * DEAL_IMAGE_H
Trackwidth  = [0] * DEAL_IMAGE_H

def linear_fit_least_squares(mid_points):
    n = len(mid_points)
    if n == 0:
        return 0, 0  # 没有点时返回默认值

    sum_x  = sum(p[0] for p in mid_points)
    sum_y  = sum(p[1] for p in mid_points)
    sum_xy = sum(p[0]*p[1] for p in mid_points)
    sum_y2 = sum(p[1]**2 for p in mid_points)

    den = n*sum_y2 - sum_y**2
    if den == 0:
        k = 0  # 所有y相同，水平线
    else:
        k = (n*sum_xy - sum_x*sum_y) / den

    b = (sum_x - k*sum_y) / n
    return k, b


def draw_fitted_line(img, k, b, color=0):
    # 直线 x = k*y + b，绘制从顶部到底部
    y0 = 0
    y1 = img.height() - 1

    x0 = int(k * y0 + b)
    x1 = int(k * y1 + b)

    # 限制在图像范围内
    x0 = max(0, min(img.width()-1, x0))
    x1 = max(0, min(img.width()-1, x1))

    img.draw_line(x0, y0, x1, y1, color)

# 安全取像素，防越界和 None
def safe_get_pixel(img, x, y, default=0):
    if 0 <= x < DEAL_IMAGE_W and 0 <= y < DEAL_IMAGE_H:
        val = img.get_pixel(x, y)
        if val is None:
            return default
        return val
    return default

def detect_zebra(img, num_lines=5, threshold=128, region="bottom"):
    w = img.width()
    h = img.height()

    # 按区域选择起始位置
    if region == "top":
        y_start = 0
        y_end = h // 3
    elif region == "middle":
        y_start = h // 3
        y_end = (2 * h) // 3
    else:  # bottom
        y_start = (2 * h) // 3
        y_end = h - 1

    # 均匀选择 num_lines 条扫描线
    step = max(1, (y_end - y_start) // num_lines)
    transitions_list = []

    for i in range(num_lines):
        y_line = y_start + i * step
        prev_val = 1 if img.get_pixel(0, y_line) > threshold else 0
        transitions = 0

        for x in range(1, w):
            cur_val = 1 if img.get_pixel(x, y_line) > threshold else 0
            if cur_val != prev_val:
                transitions += 1
                prev_val = cur_val

        transitions_list.append(transitions)

    avg_transitions = sum(transitions_list) / len(transitions_list)
    return avg_transitions, transitions_list


def Search_Line(img, Line_End, Line_Mid, Find_Line_Start):
    global Left_Line, Right_Line, Center_Line, Trackwidth
    bottom_start = DEAL_IMAGE_H * 2 // 3  # 160
    bottom_end   = DEAL_IMAGE_H - 1       # 239

    # 初始化
    for y in range(Line_End):
        Left_Line[y]   = 0
        Right_Line[y]  = DEAL_IMAGE_W - 1
        Center_Line[y] = DEAL_IMAGE_W // 2
        Trackwidth[y]  = DEAL_IMAGE_W - 1

    start_point_l = [0, Find_Line_Start]
    start_point_r = [DEAL_IMAGE_W - 1, Find_Line_Start]

    # 底部中点像素
    mid_pixel = safe_get_pixel(img, Line_Mid, Find_Line_Start)
    if mid_pixel > 128:  # 白色
        # 向左找黑
        for x in range(Line_Mid, 0, -1):
            if safe_get_pixel(img, x, Find_Line_Start) < 128 and safe_get_pixel(img, x-1, Find_Line_Start) < 128:
                start_point_l = [x, Find_Line_Start]
                break
        # 向右找黑
        for x in range(Line_Mid, DEAL_IMAGE_W-1):
            if safe_get_pixel(img, x, Find_Line_Start) < 128 and safe_get_pixel(img, x+1, Find_Line_Start) < 128:
                start_point_r = [x, Find_Line_Start]
                break
    else:  # 黑色
        for d in range(1, DEAL_IMAGE_W//2):
            if safe_get_pixel(img, Line_Mid - d, Find_Line_Start) > 128:
                start_point_r = [Line_Mid - d + 1, Find_Line_Start]
                for x in range(start_point_r[0], 0, -1):
                    if safe_get_pixel(img, x, Find_Line_Start) < 128 and safe_get_pixel(img, x-1, Find_Line_Start) < 128:
                        start_point_l = [x, Find_Line_Start]
                        break
                break
            elif safe_get_pixel(img, Line_Mid + d, Find_Line_Start) > 128:
                start_point_l = [Line_Mid + d - 1, Find_Line_Start]
                for x in range(start_point_l[0], DEAL_IMAGE_W-1):
                    if safe_get_pixel(img, x, Find_Line_Start) < 128 and safe_get_pixel(img, x+1, Find_Line_Start) < 128:
                        start_point_r = [x, Find_Line_Start]
                        break
                break

    center_point_l = start_point_l[:]
    center_point_r = start_point_r[:]
    points_l       = [center_point_l[:]]
    points_r       = [center_point_r[:]]

    breakflag = bottom_end - bottom_start + 1  # 搜索行数

    while breakflag > 0:
        breakflag -= 1

        # 生成邻域
        search_filds_l = [[center_point_l[0] + dx, center_point_l[1] + dy] for dx,dy in seeds_l]
        search_filds_r = [[center_point_r[0] + dx, center_point_r[1] + dy] for dx,dy in seeds_r]

        # 左边
        temp_l = []
        for i in range(8):
            x1,y1 = search_filds_l[i]
            x2,y2 = search_filds_l[(i+1)&7]
            if safe_get_pixel(img, x1, y1) < 128 and safe_get_pixel(img, x2, y2) > 128:
                temp_l.append([x1,y1])
        if temp_l:
            center_point_l = min(temp_l, key=lambda p:p[1])
            points_l.append(center_point_l[:])

        # 右边
        temp_r = []
        for i in range(8):
            x1,y1 = search_filds_r[i]
            x2,y2 = search_filds_r[(i+1)&7]
            if safe_get_pixel(img, x1, y1) < 128 and safe_get_pixel(img, x2, y2) > 128:
                temp_r.append([x1,y1])
        if temp_r:
            center_point_r = min(temp_r, key=lambda p:p[1])
            points_r.append(center_point_r[:])

        # 退出条件
        if len(points_l) > 3 and len(points_r) > 2:
            if (points_r[-1] == points_r[-2] == points_r[-3]) or \
               (points_l[-1] == points_l[-2] == points_l[-3]):
                break
            if abs(points_r[-1][0] - points_l[-1][0]) < 2 and \
               abs(points_r[-1][1] - points_l[-1][1]) < 2:
                break

    return points_l, points_r


def detect_corners(line_points, step=10, angle_thresh=25):
    corners = []
    n = len(line_points)
    if n < step*2+1:
        return corners  # 点太少，直接返回

    for i in range(step, n-step):
        p1 = line_points[i-step]
        p2 = line_points[i]
        p3 = line_points[i+step]

        # 向量
        v1 = (p1[0]-p2[0], p1[1]-p2[1])
        v2 = (p3[0]-p2[0], p3[1]-p2[1])

        # 向量模长
        norm1 = (v1[0]**2 + v1[1]**2) ** 0.5
        norm2 = (v2[0]**2 + v2[1]**2) ** 0.5
        if norm1 == 0 or norm2 == 0:
            continue

        # 夹角余弦
        dot = v1[0]*v2[0] + v1[1]*v2[1]
        cos_theta = dot / (norm1*norm2)
        # 限制范围，避免浮点误差
        if cos_theta > 1: cos_theta = 1
        if cos_theta < -1: cos_theta = -1

        angle = math.degrees(math.acos(cos_theta))

        # 判定为折角
        if angle < (180 - angle_thresh):
            corners.append((p2, angle))

    return corners


def count_corners(line_points, step=10, angle_thresh=25):
    corners = detect_corners(line_points, step, angle_thresh)
    return len(corners)

try:
    sensor = Sensor(id=sensor_id,width=400, height=240, fps=90)
    sensor.reset()
    sensor.set_hmirror(False)
    sensor.set_vflip(False)

    sensor.set_framesize(width=picture_width, height=picture_height, chn=CAM_CHN_ID_0)
    # 设置通道0的输出像素格式为GRAYSCALE
    sensor.set_pixformat(Sensor.GRAYSCALE, chn=CAM_CHN_ID_0)

    # 初始化显示器
    Display.init(Display.VIRT, width=DISPLAY_WIDTH, height=DISPLAY_HEIGHT, fps=60)


    MediaManager.init()
    sensor.run()

    # 配置 UART: 波特率 115200
    uart = YbUart(baudrate=115200)

    fps = time.clock()

    while True:
        fps.tick()
        os.exitpoint()

        # 捕获通道0的图像
        src_img = sensor.snapshot(chn=CAM_CHN_ID_0)

        # 图像二值化
        histogram  = src_img.get_histogram()
        Thresholds = histogram.get_threshold()
        src_img.binary([(Thresholds.value(), 255)],invert=False)

        avg_trans, trans_list = detect_zebra(src_img, num_lines=2, region="bottom")

        if avg_trans > 6:
            print("检测到斑马线")

        # 循线and返回中线坐标
        left_pts, right_pts = Search_Line(src_img, Line_End=15, Line_Mid=120, Find_Line_Start=239)

        lcorner = count_corners(left_pts)
        rcorner = count_corners(right_pts)

        if(lcorner + rcorner) >= 20 :
           print("十字")

        mid_points = []
        for l, r in zip(left_pts, right_pts):
            mid_x = (l[0] + r[0]) // 2
            mid_y = (l[1] + r[1]) // 2
            mid_points.append((mid_x, mid_y))
        # 绘制中线
        for p in mid_points:
            src_img.set_pixel(p[0], p[1], 128)

        # 拟合曲线
        k, b = linear_fit_least_squares(mid_points)
        #draw_fitted_line(src_img, k, b, color=0)

        # 显示处理后的图像
        Display.show_image(src_img,0,0,layer = Display.LAYER_OSD1)

        print(fps.fps())

        # 串口输出数据
        data_str = f"{k}\r\n"
        uart.write(data_str.encode('utf-8'))

except KeyboardInterrupt as e:
    print("用户停止: ", e)
except BaseException as e:
    print(f"异常: {e}")
finally:
    # 停止传感器运行
    if isinstance(sensor, Sensor):
        sensor.stop()
    # 反初始化显示模块
    Display.deinit()
    os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
    time.sleep_ms(100)

    # 释放媒体缓冲区
    MediaManager.deinit()
