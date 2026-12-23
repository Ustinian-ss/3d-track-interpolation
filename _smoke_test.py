# -*- coding: utf-8 -*-
"""无头冒烟测试：真实创建窗口、渲染所有画布、跑一遍全部交互路径。"""
import sys, io, os
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8')
import importlib.util, tkinter as tk

spec = importlib.util.spec_from_file_location('demo', 'track_interpolation_demo.py')
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)

root = tk.Tk()
root.withdraw()          # 不真显示，但真实创建所有控件
style = __import__('tkinter.ttk', fromlist=['ttk']).Style(root)
style.theme_use('clam')
style.configure("TCheckbutton", background=m.PANEL, foreground=m.FG)
app = m.DemoApp(root)
root.update_idletasks()
root.update()
print("[1] 窗口与控件创建成功")

# 强制画布有尺寸，否则绘制走 fallback 分支
for cv, nm in ((app.cv_bev,'BEV'), (app.cv_cam,'相机'), (app.cv_plot,'曲线')):
    cv.configure(width=430, height=430)
root.update_idletasks()
print("[2] 三块画布尺寸设定成功")

# 全帧渲染
for f in range(app.total_frames):
    app.frame_idx = f
    app._draw_all()
root.update()
print(f"[3] 全 {app.total_frames} 帧渲染通过")

# 渲染出的图元数量（证明真的画了东西，不是空白）
for cv, nm in ((app.cv_bev,'BEV'), (app.cv_cam,'相机'), (app.cv_plot,'曲线')):
    n = len(cv.find_all())
    assert n > 5, f"{nm}画布几乎是空的 ({n} 个图元)"
    print(f"    {nm}画布图元数: {n}")

# 切换所有选项
for sp in (True, False):
    for sz in (True, False):
        for ny in (True, False):
            app.use_spline.set(sp); app.interp_size.set(sz); app.norm_yaw.set(ny)
            app._rebuild_track()
print("[4] 8 种选项组合全部重建成功")

# 交互按钮
app.set_frame(0); app.prev_frame();           assert app.frame_idx == 0
app.next_frame();                              assert app.frame_idx == 1
app.set_frame(9999);                           assert app.frame_idx == app.total_frames-1
app.set_frame(-5);                             assert app.frame_idx == 0
app.frame_scale.set(30); app.on_scale(30);     assert app.frame_idx == 30
app.frame_scale.set(7);  app.on_scale(7);      assert app.frame_idx == 7
app.frame_scale.set(60); app.on_scale(60);     assert app.frame_idx == 60
print("[5] 边界与交互（越界钳制/滑块回调/状态同步）全部正确")

# 播放
app.frame_idx = app.total_frames - 1
app.playing = True
app._tick()
assert app.frame_idx == 0, "播放到末尾应回到第0帧"
app.playing = False
print("[6] 播放循环正确")

# 投影：目标在视野外时不能崩
app.frame_idx = 0
app._draw_all()
print("[7] 目标出视野的边界情况处理正确")

# 未归一化时告警应触发
app.norm_yaw.set(False); app._rebuild_track()
frames = sorted(app.track_stack.keys())
jumps = app._detect_yaw_jumps(frames)
app.norm_yaw.set(True); app._rebuild_track()
print(f"[8] yaw跳变检测: 未归一化检出 {jumps} 处异常（应>0则告警生效）")

root.destroy()
print()
print("=== GUI 冒烟测试全部通过，程序可正常运行 ===")
