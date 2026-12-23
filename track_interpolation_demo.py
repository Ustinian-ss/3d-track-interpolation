# -*- coding: utf-8 -*-
"""
3D 轨迹插值演示程序
================================================================
用最直观的方式，演示自动驾驶 3D 标注里"根据一条线移动框"的原理。

你会看到三块画面：
  左  : 俯视图(BEV) —— 从上往下看，框怎么沿着轨迹移动
  中  : 相机视图    —— 模拟车载相机，框投到图像上是什么样
  右  : 参数曲线    —— 位置 / 朝向 yaw / 速度 随时间怎么变

以及一个"环绕问题"对照区，让你亲眼看到不做角度归一化会错成什么样。

零依赖：只用 Python 标准库 tkinter + 数学计算，不联网、不装库。
================================================================
"""

import math
import tkinter as tk
from tkinter import ttk


# ================================================================
# 第 1 部分：核心算法
# ================================================================

def norm_angle_180(deg):
    """把角度归一化到 [-180, 180)。

    这是 3D 标注里最重要的一个函数。
    没有它，359 度和 1 度之间插值会走 358 度的大圈。
    """
    return (deg + 180.0) % 360.0 - 180.0


def lerp(a, b, t):
    """线性插值：t=0 返回 a，t=1 返回 b。"""
    return a + (b - a) * t


def catmull_rom(p0, p1, p2, p3, t):
    """Catmull-Rom 样条插值（用于让转弯轨迹变平滑）。

    只需要 4 个控制点，曲线一定穿过中间两个点。
    0.5 这个系数是 Catmull-Rom 的标准张力。
    """
    t2 = t * t
    t3 = t2 * t
    return 0.5 * (
        (2 * p1)
        + (-p0 + p2) * t
        + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
        + (-p0 + 3 * p1 - 3 * p2 + p3) * t3
    )


class Box3D:
    """一个 3D 立方体框。

    参数顺序和行业通用约定一致：
        x, y, z   : 中心点位置（米）
        l, w, h   : 长、宽、高（米）
        yaw       : 朝向角（度），绕 Z 轴旋转
    """

    def __init__(self, x, y, z, l, w, h, yaw):
        self.x, self.y, self.z = x, y, z
        self.l, self.w, self.h = l, w, h
        self.yaw = yaw

    def copy(self):
        return Box3D(self.x, self.y, self.z, self.l, self.w, self.h, self.yaw)

    def as_tuple(self):
        return (self.x, self.y, self.z, self.l, self.w, self.h, self.yaw)

    @staticmethod
    def from_tuple(t):
        return Box3D(*t[:7])


def interpolate_boxes(box_a, box_b, t, interpolate_size=False,
                      normalize_yaw=True):
    """在 box_a 和 box_b 之间插值出一个新框。

    这是整个演示的核心函数，也是真实标注工具里干活的函数。

    interpolate_size:
        False（推荐）—— 长宽高保持不变。同一个物体尺寸是固定的，
                       如果尺寸在变，通常是标注错误。
        True          —— 尺寸也做插值。开启后你会看到框会"呼吸"。

    normalize_yaw:
        True （正确）—— 朝向按最短路径转。
        False（错误）—— 直接线性插值，359° 到 1° 会绕一大圈。
    """
    x = lerp(box_a.x, box_b.x, t)
    y = lerp(box_a.y, box_b.y, t)
    z = lerp(box_a.z, box_b.z, t)

    if interpolate_size:
        l = lerp(box_a.l, box_b.l, t)
        w = lerp(box_a.w, box_b.w, t)
        h = lerp(box_a.h, box_b.h, t)
    else:
        l, w, h = box_a.l, box_a.w, box_a.h

    if normalize_yaw:
        d = norm_angle_180(box_b.yaw - box_a.yaw)
    else:
        d = box_b.yaw - box_a.yaw
    yaw = box_a.yaw + d * t

    return Box3D(x, y, z, l, w, h, yaw)


def build_track_stack(keyframe_map, total_frames, use_spline=False,
                      interpolate_size=False, normalize_yaw=True):
    """根据关键帧，生成整段序列每一帧的框。

    keyframe_map: {帧号: Box3D}
    total_frames: 总帧数

    返回: {帧号: Box3D}，包含每一帧。

    真实工具里这一步就是点一下"插值"按钮做的事。
    """
    keys = sorted(keyframe_map.keys())
    if not keys:
        return {}

    boxes = {}

    for fi in range(total_frames):
        # 落在关键帧上，直接用
        if fi in keyframe_map:
            boxes[fi] = keyframe_map[fi].copy()
            continue

        # 在第一个关键帧之前 / 最后一个之后：保持不变
        if fi < keys[0]:
            boxes[fi] = keyframe_map[keys[0]].copy()
            continue
        if fi > keys[-1]:
            boxes[fi] = keyframe_map[keys[-1]].copy()
            continue

        # 找到它夹在哪两个关键帧之间
        left = right = None
        for i in range(len(keys) - 1):
            if keys[i] < fi < keys[i + 1]:
                left, right = keys[i], keys[i + 1]
                break

        if left is None:
            boxes[fi] = keyframe_map[keys[0]].copy()
            continue

        # 归一化的区间位置 0~1
        t = (fi - left) / float(right - left)

        if use_spline:
            # 样条需要前后各一个点当控制点
            idx = keys.index(left)
            i0 = max(0, idx - 1)
            i1 = idx
            i2 = idx + 1
            i3 = min(len(keys) - 1, idx + 2)
            p0, p1, p2, p3 = (keyframe_map[keys[i0]], keyframe_map[keys[i1]],
                              keyframe_map[keys[i2]], keyframe_map[keys[i3]])
            # 对每个参数分别做样条
            vals = []
            for attr in ("x", "y", "z", "l", "w", "h"):
                vals.append(catmull_rom(getattr(p0, attr), getattr(p1, attr),
                                        getattr(p2, attr), getattr(p3, attr), t))
            # 朝向单独处理：角度是多值的，必须先把控制点"展开"到同一圈
            # 再拟合曲线，否则样条会在 360° 边界上产生剧烈摆动。
            if normalize_yaw:
                d0 = p1.yaw + norm_angle_180(p0.yaw - p1.yaw)
                d2 = p1.yaw + norm_angle_180(p2.yaw - p1.yaw)
                d3 = p1.yaw + norm_angle_180(p3.yaw - p1.yaw)
            else:
                # 故意不做展开，用来演示错误效果
                d0, d2, d3 = p0.yaw, p2.yaw, p3.yaw
            yaw = catmull_rom(d0, p1.yaw, d2, d3, t)
            boxes[fi] = Box3D(vals[0], vals[1], vals[2],
                              vals[3], vals[4], vals[5], yaw)
        else:
            boxes[fi] = interpolate_boxes(keyframe_map[left],
                                          keyframe_map[right], t,
                                          interpolate_size, normalize_yaw)

    return boxes


# ================================================================
# 第 2 部分：场景数据（模拟一段真实的车辆运动）
# ================================================================

def make_default_scene():
    """造一段真实的车辆运动场景：直行 → 右转 → 调头。

    特意让朝向跨越 360° 边界（350° -> 0° -> 40°），
    这样你一取消勾选「朝向角度归一化」，就能立刻看到框疯狂打转。
    """
    total_frames = 61

    keyframes = {
        0:  Box3D(x=-22.0, y=-5.0, z=0.75, l=4.5, w=1.9, h=1.5, yaw=350.0),
        30: Box3D(x=0.0,   y=-5.0, z=0.75, l=4.5, w=1.9, h=1.5, yaw=0.0),
        60: Box3D(x=16.0,  y=6.0,  z=0.75, l=4.5, w=1.9, h=1.5, yaw=40.0),
    }

    return keyframes, total_frames


# ================================================================
# 第 3 部分：界面
# ================================================================

BG = "#12151c"
PANEL = "#1a1f2b"
GRID = "#2a3242"
FG = "#e6ebf5"
DIM = "#7d8899"
ACCENT = "#4ea1ff"
ACCENT2 = "#ffb454"
OKC = "#3ddc84"
ERRC = "#ff5f7e"
TRACK = "#3ddc84"


class DemoApp:
    def __init__(self, root):
        self.root = root
        root.title("3D 轨迹插值演示 —— 框是怎么沿着一条线移动的")
        root.configure(bg=BG)
        root.geometry("1400x880")

        self.keyframes, self.total_frames = make_default_scene()
        self.frame_idx = 0
        self.playing = False
        self.track_stack = {}

        self.use_spline = tk.BooleanVar(value=False)
        self.interp_size = tk.BooleanVar(value=False)
        self.norm_yaw = tk.BooleanVar(value=True)
        self.show_trail = tk.BooleanVar(value=True)
        self._syncing = False          # 防止滑块与状态互相触发

        self._build_ui()
        self._rebuild_track()
        self._draw_all()

    # ---------- 界面搭建 ----------

    def _build_ui(self):
        # 顶部标题
        top = tk.Frame(self.root, bg=BG)
        top.pack(fill="x", padx=14, pady=(12, 6))
        tk.Label(top, text="3D 轨迹插值演示", bg=BG, fg=FG,
                 font=("Microsoft YaHei UI", 17, "bold")).pack(side="left")
        tk.Label(top,
                 text="  关键帧 → 自动生成中间帧 → 连成轨迹",
                 bg=BG, fg=DIM, font=("Microsoft YaHei UI", 10)).pack(side="left")

        # 控制区
        ctrl = tk.Frame(self.root, bg=PANEL)
        ctrl.pack(fill="x", padx=14, pady=6)

        row1 = tk.Frame(ctrl, bg=PANEL)
        row1.pack(fill="x", padx=10, pady=(9, 4))

        tk.Label(row1, text="插值方式：", bg=PANEL, fg=FG,
                 font=("Microsoft YaHei UI", 10)).pack(side="left")
        ttk.Checkbutton(row1, text="曲线样条（转弯更贴合）",
                        variable=self.use_spline,
                        command=self._rebuild_track).pack(side="left", padx=4)
        ttk.Checkbutton(row1, text="尺寸也插值（不推荐）",
                        variable=self.interp_size,
                        command=self._rebuild_track).pack(side="left", padx=4)
        ttk.Checkbutton(row1, text="朝向角度归一化（正确）",
                        variable=self.norm_yaw,
                        command=self._rebuild_track).pack(side="left", padx=4)
        ttk.Checkbutton(row1, text="显示轨迹线",
                        variable=self.show_trail,
                        command=self._draw_all).pack(side="left", padx=4)

        row2 = tk.Frame(ctrl, bg=PANEL)
        row2.pack(fill="x", padx=10, pady=(4, 10))

        tk.Button(row2, text="◀ 上一帧", command=self.prev_frame,
                  bg="#2a3242", fg=FG, relief="flat", width=10,
                  font=("Microsoft YaHei UI", 10)).pack(side="left", padx=3)
        self.btn_play = tk.Button(row2, text="▶ 播放", command=self.toggle_play,
                                  bg="#2d6cdf", fg="white", relief="flat",
                                  width=10, font=("Microsoft YaHei UI", 10))
        self.btn_play.pack(side="left", padx=3)
        tk.Button(row2, text="下一帧 ▶", command=self.next_frame,
                  bg="#2a3242", fg=FG, relief="flat", width=10,
                  font=("Microsoft YaHei UI", 10)).pack(side="left", padx=3)

        self.frame_scale = tk.Scale(row2, from_=0, to=self.total_frames - 1,
                                    orient="horizontal", length=420,
                                    bg=PANEL, fg=FG, highlightthickness=0,
                                    troughcolor="#2a3242", label="",
                                    command=self.on_scale, showvalue=False)
        self.frame_scale.pack(side="left", padx=14)

        self.lbl_frame = tk.Label(row2, text="", bg=PANEL, fg=ACCENT2,
                                  font=("Consolas", 11, "bold"), width=26,
                                  anchor="w")
        self.lbl_frame.pack(side="left", padx=6)

        # 三块画布
        body = tk.Frame(self.root, bg=BG)
        body.pack(fill="both", expand=True, padx=14, pady=(0, 6))

        left = tk.Frame(body, bg=BG)
        left.pack(side="left", fill="both", expand=True)
        tk.Label(left, text="① 俯视图 BEV —— 框沿轨迹移动", bg=BG, fg=ACCENT,
                 font=("Microsoft YaHei UI", 10, "bold")).pack(anchor="w")
        self.cv_bev = tk.Canvas(left, bg=PANEL, highlightthickness=1,
                                highlightbackground=GRID)
        self.cv_bev.pack(fill="both", expand=True, pady=(3, 0))

        mid = tk.Frame(body, bg=BG)
        mid.pack(side="left", fill="both", expand=True, padx=10)
        tk.Label(mid, text="② 相机视图 —— 框投到图像上", bg=BG, fg=ACCENT,
                 font=("Microsoft YaHei UI", 10, "bold")).pack(anchor="w")
        self.cv_cam = tk.Canvas(mid, bg=PANEL, highlightthickness=1,
                                highlightbackground=GRID)
        self.cv_cam.pack(fill="both", expand=True, pady=(3, 0))

        right = tk.Frame(body, bg=BG)
        right.pack(side="left", fill="both", expand=True)
        tk.Label(right, text="③ 参数曲线 —— 位置 / 朝向 / 速度",
                 bg=BG, fg=ACCENT,
                 font=("Microsoft YaHei UI", 10, "bold")).pack(anchor="w")
        self.cv_plot = tk.Canvas(right, bg=PANEL, highlightthickness=1,
                                 highlightbackground=GRID)
        self.cv_plot.pack(fill="both", expand=True, pady=(3, 0))

        # 底部说明
        self.lbl_info = tk.Label(self.root, text="", bg=BG, fg=DIM,
                                 font=("Microsoft YaHei UI", 9),
                                 justify="left", anchor="w")
        self.lbl_info.pack(fill="x", padx=16, pady=(2, 10))

        self._set_info_default()

    def _set_info_default(self):
        txt = (
            "提示：按 空格 播放/暂停，← → 单帧步进，拖动滑块任意跳帧。\n"
            "重点看：① 绿色虚线 = 关键帧连成的轨迹；② 白色实框 = 当前帧；"
            "③ 把「朝向角度归一化」取消勾选，看右侧 yaw 曲线怎么变成一条直线——那就是错误标注。"
        )
        self.lbl_info.config(text=txt)

    # ---------- 数据 ----------

    def _rebuild_track(self):
        self.track_stack = build_track_stack(
            self.keyframes, self.total_frames,
            use_spline=self.use_spline.get(),
            interpolate_size=self.interp_size.get(),
            normalize_yaw=self.norm_yaw.get(),
        )
        self._draw_all()

    def on_scale(self, value):
        if self._syncing:
            return
        self.frame_idx = int(float(value))
        self._draw_all()

    def set_frame(self, idx):
        idx = max(0, min(self.total_frames - 1, idx))
        self.frame_idx = idx
        # tk.Scale.set() 不会触发 command 回调，必须手动同步状态后重绘
        self._syncing = True
        self.frame_scale.set(idx)
        self._syncing = False
        self._draw_all()

    def prev_frame(self):
        self.set_frame(self.frame_idx - 1)

    def next_frame(self):
        self.set_frame(self.frame_idx + 1)

    def toggle_play(self):
        self.playing = not self.playing
        self.btn_play.config(text="⏸ 暂停" if self.playing else "▶ 播放")
        if self.playing:
            self._tick()

    def _tick(self):
        if not self.playing:
            return
        nxt = self.frame_idx + 1
        if nxt >= self.total_frames:
            nxt = 0
        self.set_frame(nxt)
        self.root.after(60, self._tick)

    # ---------- 绘制 ----------

    def _draw_all(self):
        self._draw_bev()
        self._draw_camera()
        self._draw_plots()
        self._update_label()

    def _update_label(self):
        box = self.track_stack.get(self.frame_idx)
        is_key = self.frame_idx in self.keyframes
        tag = "  ★ 关键帧" if is_key else "  （自动插值）"
        if box:
            text = ("帧 %3d / %d%s   yaw=%.1f°"
                    % (self.frame_idx, self.total_frames - 1, tag, box.yaw))
        else:
            text = "帧 %d" % self.frame_idx
        self.lbl_frame.config(text=text,
                              fg=ACCENT2 if is_key else OKC)

    # ---- ① 俯视图 ----

    def _world_to_bev(self, x, y, w, h, bounds):
        xmin, xmax, ymin, ymax = bounds
        pad = 34
        sx = (w - 2 * pad) / max(1e-6, (xmax - xmin))
        sy = (h - 2 * pad) / max(1e-6, (ymax - ymin))
        s = min(sx, sy)
        cx = (xmin + xmax) / 2.0
        cy = (ymin + ymax) / 2.0
        px = w / 2.0 + (x - cx) * s
        py = h / 2.0 - (y - cy) * s
        return px, py, s

    def _draw_bev(self):
        cv = self.cv_bev
        cv.delete("all")
        w = cv.winfo_width() or 420
        h = cv.winfo_height() or 420

        allx = [b.x for b in self.track_stack.values()]
        ally = [b.y for b in self.track_stack.values()]
        if not allx:
            return
        margin = 12
        bounds = (min(allx) - margin, max(allx) + margin,
                  min(ally) - margin, max(ally) + margin)

        # 网格
        xmin, xmax, ymin, ymax = bounds
        gx = int(math.floor(xmin / 10.0) * 10)
        while gx <= xmax:
            px, _, _ = self._world_to_bev(gx, 0, w, h, bounds)
            cv.create_line(px, 0, px, h, fill=GRID, dash=(2, 4))
            cv.create_text(px + 3, h - 10, text=str(gx), fill=DIM,
                           font=("Consolas", 7), anchor="w")
            gx += 10
        gy = int(math.floor(ymin / 10.0) * 10)
        while gy <= ymax:
            _, py, _ = self._world_to_bev(0, gy, w, h, bounds)
            cv.create_line(0, py, w, py, fill=GRID, dash=(2, 4))
            gy += 10

        # 轨迹线（关键帧连成的那条"线"）
        if self.show_trail.get():
            pts = []
            for fi in range(self.total_frames):
                b = self.track_stack.get(fi)
                if b:
                    px, py, _ = self._world_to_bev(b.x, b.y, w, h, bounds)
                    pts.extend([px, py])
            if len(pts) >= 4:
                cv.create_line(*pts, fill=TRACK, width=2, dash=(6, 4))

        # 关键帧标记
        for fi, kb in self.keyframes.items():
            px, py, _ = self._world_to_bev(kb.x, kb.y, w, h, bounds)
            cv.create_oval(px - 5, py - 5, px + 5, py + 5,
                           outline=ACCENT2, width=2)
            cv.create_text(px + 9, py - 10, text="K%d" % fi,
                           fill=ACCENT2, font=("Consolas", 8), anchor="w")

        # 当前框
        cur = self.track_stack.get(self.frame_idx)
        if cur:
            self._draw_box_bev(cv, cur, w, h, bounds, FG, 2)
            # 朝向箭头
            px, py, s = self._world_to_bev(cur.x, cur.y, w, h, bounds)
            ang = math.radians(cur.yaw)
            ex = px + math.cos(ang) * (cur.l / 2.0) * s
            ey = py - math.sin(ang) * (cur.l / 2.0) * s
            cv.create_line(px, py, ex, ey, fill=ACCENT, width=3,
                           arrow="last")

        # 图例
        cv.create_text(w - 10, 12, anchor="ne", fill=DIM,
                       font=("Microsoft YaHei UI", 8),
                       text="俯视图  单位:米  虚线=轨迹")

    def _draw_box_bev(self, cv, box, w, h, bounds, color, width):
        ang = math.radians(box.yaw)
        hl, hw = box.l / 2.0, box.w / 2.0
        corners = [(-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw)]
        poly = []
        for cx, cy in corners:
            rx = cx * math.cos(ang) - cy * math.sin(ang) + box.x
            ry = cx * math.sin(ang) + cy * math.cos(ang) + box.y
            px, py, _ = self._world_to_bev(rx, ry, w, h, bounds)
            poly.extend([px, py])
        cv.create_polygon(*poly, outline=color, fill="", width=width)

    # ---- ② 相机视图 ----

    def _project(self, box, cam_z=1.6):
        """把 3D 框投影到相机图像上（简化针孔模型）。

        这是 3D 标注工具里真正在跑的计算：世界坐标 -> 相机坐标 -> 像素。
        """
        # 相机在原点上方 cam_z，朝 +x 方向看
        rx = box.x
        ry = box.y
        rz = box.z - cam_z

        if rx < 2.0:      # 在相机后面或太近
            return None

        f = 900.0         # 焦距（像素）
        cx, cy = 0.0, 0.0

        ang = math.radians(box.yaw)
        hl, hw, hh = box.l / 2.0, box.w / 2.0, box.h / 2.0
        pts = []
        for dx in (-hl, hl):
            for dy in (-hw, hw):
                for dz in (-hh, hh):
                    # 旋转到世界
                    wx = dx * math.cos(ang) - dy * math.sin(ang) + rx
                    wy = dx * math.sin(ang) + dy * math.cos(ang) + ry
                    wz = dz + rz
                    if wx < 0.5:
                        return None
                    u = f * wy / wx + cx
                    v = f * (-wz) / wx + cy
                    pts.append((u, v, wx))
        return pts

    def _draw_camera(self):
        cv = self.cv_cam
        cv.delete("all")
        w = cv.winfo_width() or 420
        h = cv.winfo_height() or 420
        W, H = 1280.0, 720.0          # 模拟图像分辨率
        scale = min(w / W, h / H)
        ox = (w - W * scale) / 2.0
        oy = (h - H * scale) / 2.0

        def to_canvas(u, v):
            return ox + (u + W / 2.0) * scale, oy + (v + H / 2.0) * scale

        # 图像边框
        cv.create_rectangle(ox, oy, ox + W * scale, oy + H * scale,
                            outline=GRID, fill="#0d1017")
        cv.create_text(ox + 8, oy + 12, anchor="nw", fill=DIM,
                       font=("Microsoft YaHei UI", 8),
                       text="模拟车载相机 1280x720")

        # 地平线
        hz = H / 2.0
        p1 = to_canvas(-W / 2, hz)
        p2 = to_canvas(W / 2, hz)
        cv.create_line(p1[0], p1[1], p2[0], p2[1], fill=GRID, dash=(4, 4))

        # 历史帧投影（淡淡的残影，体现运动）
        if self.show_trail.get():
            for fi in range(0, self.total_frames, 4):
                b = self.track_stack.get(fi)
                if not b:
                    continue
                pts = self._project(b)
                if not pts:
                    continue
                pxs = [p[0] for p in pts]
                pys = [p[1] for p in pts]
                x1, y1 = to_canvas(min(pxs), min(pys))
                x2, y2 = to_canvas(max(pxs), max(pys))
                cv.create_rectangle(x1, y1, x2, y2, outline="#243044")

        # 当前帧投影
        cur = self.track_stack.get(self.frame_idx)
        if cur:
            pts = self._project(cur)
            if pts:
                # 画立方体的 12 条棱
                idx = 0
                p3 = []
                for dx in (-1, 1):
                    for dy in (-1, 1):
                        for dz in (-1, 1):
                            p3.append(pts[idx])
                            idx += 1
                edges = [(0, 1), (0, 2), (0, 4), (1, 3), (1, 5),
                         (2, 3), (2, 6), (3, 7), (4, 5), (4, 6),
                         (5, 7), (6, 7)]
                for a, b_ in edges:
                    pa = to_canvas(p3[a][0], p3[a][1])
                    pb = to_canvas(p3[b_][0], p3[b_][1])
                    cv.create_line(pa[0], pa[1], pb[0], pb[1],
                                   fill=OKC, width=2)
                # 外接矩形
                pxs = [p[0] for p in pts]
                pys = [p[1] for p in pts]
                x1, y1 = to_canvas(min(pxs), min(pys))
                x2, y2 = to_canvas(max(pxs), max(pys))
                cv.create_rectangle(x1, y1, x2, y2, outline=ACCENT,
                                    width=1, dash=(3, 3))
                cv.create_text(x1, y1 - 9, text="track_id=1",
                               fill=ACCENT2, font=("Consolas", 8), anchor="w")
            else:
                cv.create_text(w / 2, h / 2, text="目标在相机视野之外",
                               fill=DIM, font=("Microsoft YaHei UI", 10))

        cv.create_text(w - 10, 12, anchor="ne", fill=DIM,
                       font=("Microsoft YaHei UI", 8),
                       text="虚线框=历史位置残影")

    # ---- ③ 参数曲线 ----

    def _draw_plots(self):
        cv = self.cv_plot
        cv.delete("all")
        w = cv.winfo_width() or 420
        h = cv.winfo_height() or 420
        cv.create_rectangle(1, 1, w - 1, h - 1, outline=GRID)

        frames = sorted(self.track_stack.keys())
        if not frames:
            return

        # 三个子图
        plots = [
            ("位置 x (米)", [self.track_stack[f].x for f in frames], ACCENT),
            ("朝向 yaw (度)", [self.track_stack[f].yaw for f in frames], ACCENT2),
            ("速度 (米/帧)", self._speed_series(frames), OKC),
        ]

        ph = (h - 20) / 3.0
        for i, (title, series, color) in enumerate(plots):
            top = 8 + i * ph
            hgt = ph - 20
            left, right = 62, w - 16

            cv.create_text(left, top - 2, text=title, fill=FG, anchor="sw",
                           font=("Microsoft YaHei UI", 8))

            vals = series if series else [0.0]
            vmin, vmax = min(vals), max(vals)
            if abs(vmax - vmin) < 1e-9:
                vmax = vmin + 1.0
            pad = (vmax - vmin) * 0.15
            vmin -= pad
            vmax += pad

            # 轴
            cv.create_line(left, top, left, top + hgt, fill=GRID)
            cv.create_line(left, top + hgt, right, top + hgt, fill=GRID)
            cv.create_text(left - 5, top, text="%.0f" % vmax, fill=DIM,
                           anchor="e", font=("Consolas", 7))
            cv.create_text(left - 5, top + hgt, text="%.0f" % vmin, fill=DIM,
                           anchor="e", font=("Consolas", 7))

            def px(fi):
                return left + (right - left) * fi / float(len(frames) - 1 or 1)

            def py(v):
                return top + hgt - (v - vmin) / (vmax - vmin) * hgt

            # 关键帧竖线
            for kf in self.keyframes:
                if kf in frames:
                    kx = px(frames.index(kf))
                    cv.create_line(kx, top, kx, top + hgt,
                                   fill="#3a4560", dash=(2, 3))

            # 曲线
            pts = []
            for fi, f in enumerate(frames):
                pts.extend([px(fi), py(series[fi])])
            if len(pts) >= 4:
                cv.create_line(*pts, fill=color, width=2)

            # 当前帧游标
            ci = self.frame_idx if self.frame_idx < len(frames) else 0
            cxp = px(ci)
            cv.create_line(cxp, top, cxp, top + hgt, fill=ERRC, width=1)
            if series:
                cv.create_oval(cxp - 3, py(series[ci]) - 3,
                               cxp + 3, py(series[ci]) + 3,
                               fill=ERRC, outline="")

        # 底部告警：yaw 跳变检测
        jumps = self._detect_yaw_jumps(frames)
        msg = ("朝向曲线平直 = 角度未归一化（错误）"
               if not self.norm_yaw.get() else
               "朝向曲线平滑 = 处理正确")
        cv.create_text(w / 2, h - 6, text=msg,
                       fill=ERRC if jumps > 0 else DIM,
                       font=("Microsoft YaHei UI", 8))

    def _speed_series(self, frames):
        out = []
        for i, f in enumerate(frames):
            if i == 0:
                out.append(0.0)
                continue
            a = self.track_stack[frames[i - 1]]
            b = self.track_stack[f]
            d = math.hypot(b.x - a.x, b.y - a.y)
            out.append(d)
        return out

    def _detect_yaw_jumps(self, frames):
        """检测轨迹里的朝向异常。

        单纯看「相邻帧差值」是抓不到环绕问题的——插值出来的曲线本身
        是连续的，错的是它整体绕了一大圈。所以这里改成两步判定：
          1. 帧间角度突变（真跳变）
          2. 用同一组关键帧跑一遍正确归一化，比对结果偏差（环绕错误）
        """
        cnt = 0

        # 判定 1：相邻帧突变
        for i in range(1, len(frames)):
            a = self.track_stack[frames[i - 1]].yaw
            b = self.track_stack[frames[i]].yaw
            if abs(norm_angle_180(b - a)) > 30:
                cnt += 1

        # 判定 2：与「正确归一化」的结果比对
        if not self.norm_yaw.get():
            ref = build_track_stack(self.keyframes, self.total_frames,
                                    use_spline=self.use_spline.get(),
                                    interpolate_size=self.interp_size.get(),
                                    normalize_yaw=True)
            for f in frames:
                a = self.track_stack.get(f)
                b = ref.get(f)
                if a and b:
                    if abs(norm_angle_180(a.yaw - b.yaw)) > 5.0:
                        cnt += 1

        return cnt


# ================================================================
# 第 4 部分：启动
# ================================================================

def main():
    root = tk.Tk()
    try:
        root.tk.call("tk", "scaling", 1.15)
    except Exception:
        pass
    # 让 ttk 控件配色贴合暗色主题
    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except Exception:
        pass
    style.configure("TCheckbutton", background=PANEL, foreground=FG,
                    font=("Microsoft YaHei UI", 9))
    style.map("TCheckbutton",
              background=[("active", PANEL)],
              foreground=[("active", FG)])

    app = DemoApp(root)

    root.bind("<space>", lambda e: app.toggle_play())
    root.bind("<Left>", lambda e: app.prev_frame())
    root.bind("<Right>", lambda e: app.next_frame())

    root.mainloop()


if __name__ == "__main__":
    main()
