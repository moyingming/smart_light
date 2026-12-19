# -*- coding: utf-8 -*-
"""
hand_tuner.py —— ESP32-S3 手部检测实时调参台

界面参考 esp32_gesture/tools/live_view.py：
  深色面板、指标卡、工具栏、暂停/旋转/镜像/缩放、检测框叠加、保存帧。

用法：
    python tools/hand_tuner.py --port COM21
    默认 921600（和固件控制台一致）

原理：
    固件每帧发 `ST ...`，按 dump 间隔发 80x60 灰度图（base64）；
    本工具往串口写 `aec=500` 之类的命令，固件立即生效。
"""
import argparse
import base64
import os
import queue
import re
import threading
import time
import tkinter as tk

import serial
from PIL import Image, ImageTk


# ─────────────────────────────────────────── 串口线程
class SerialWorker(threading.Thread):
    def __init__(self, port, baud, out_q):
        super().__init__(daemon=True)
        self.port = port
        self.baud = baud
        self.out_q = out_q
        self.ser = None
        self.stop_flag = False
        self.write_lock = threading.Lock()

    def run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.2)
        except Exception as e:
            self.out_q.put(('error', f'打开串口失败: {e}'))
            return
        self.out_q.put(('info', f'已连接 {self.port} @ {self.baud}'))
        try:
            self.ser.write(b'dump=300\n')
            self.ser.write(b'status\n')
        except Exception:
            pass

        buf = b''
        img_w = img_h = 0
        img_parts = []
        in_img = False
        while not self.stop_flag:
            try:
                data = self.ser.read(8192)
            except Exception as e:
                self.out_q.put(('error', f'读串口失败: {e}'))
                break
            if not data:
                continue
            buf += data
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                s = line.decode('utf-8', errors='replace').strip()
                if not s:
                    continue
                if s.startswith('ST '):
                    self.out_q.put(('st', s))
                elif s.startswith('IMG_BEGIN'):
                    toks = s.split()
                    if len(toks) >= 3:
                        img_w, img_h = int(toks[1]), int(toks[2])
                        img_parts = []
                        in_img = True
                elif s.startswith('IMG:') and in_img:
                    img_parts.append(s[4:])
                elif s.startswith('IMG_END') and in_img:
                    in_img = False
                    try:
                        raw = base64.b64decode(''.join(img_parts))
                        if len(raw) >= img_w * img_h:
                            self.out_q.put(('img', (img_w, img_h, raw[:img_w * img_h])))
                    except Exception:
                        pass
                elif s.startswith('PARAM') or s.startswith('CMD'):
                    self.out_q.put(('info', s))

    def send(self, text):
        if not self.ser:
            return
        try:
            with self.write_lock:
                self.ser.write((text + '\n').encode('ascii'))
        except Exception as e:
            self.out_q.put(('error', f'写串口失败: {e}'))

    def stop(self):
        self.stop_flag = True


# ─────────────────────────────────────────── 解析 ST 行
_ST_RE = re.compile(r'(\w+)=([-\d.,]+)')

def parse_st(line):
    d = {}
    for k, v in _ST_RE.findall(line):
        if ',' in v:
            try:
                d[k] = [int(x) for x in v.split(',')]
            except ValueError:
                d[k] = v
        else:
            try:
                d[k] = float(v) if '.' in v else int(v)
            except ValueError:
                d[k] = v
    return d


# ─────────────────────────────────────────── GUI
class App:
    BG = "#101722"
    PANEL = "#192331"
    TEXT = "#e2eaf4"
    MUTED = "#8d9eb3"
    ACCENT = "#59d4bc"
    WARN = "#f2a65a"
    GOOD = "#59e099"

    def __init__(self, root, port, baud):
        self.root = root
        self.q = queue.Queue()
        self.worker = SerialWorker(port, baud, self.q)
        self.worker.start()

        self.rot = 0
        self.flip = False
        self.paused = False
        self.scale = 6
        self.default_scale = 6
        self.last_st = {}
        self.last_img = None
        self.fps = 0.0
        self.fps_t = time.monotonic()
        self.fps_n = 0
        self._photo = None

        # 这些必须在建滑块之前初始化：Scale 设置初值会触发回调
        self.vars = {}
        self._last_send = {}
        self._pending = None

        root.title("手势台灯 · S3 调参台")
        root.configure(bg=self.BG)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry("%dx%d" % (min(1180, sw - 60), min(760, sh - 90)))
        root.minsize(min(900, sw - 60), min(560, sh - 90))
        root.protocol("WM_DELETE_WINDOW", self.quit)
        root.columnconfigure(0, weight=1)
        root.rowconfigure(1, weight=1)

        # ---- header ----
        header = tk.Frame(root, bg=self.BG)
        header.grid(row=0, column=0, sticky="ew", padx=18, pady=(12, 8))
        self._label(header, "S3 调参台", size=18, bold=True).pack(side="left")
        self._label(header, f"{port}  /  {baud} baud", color=self.MUTED).pack(side="left", padx=18)
        self.link = self._label(header, "● 等待数据", color=self.ACCENT)
        self.link.pack(side="right")

        # ---- body ----
        body = tk.Frame(root, bg=self.BG)
        body.grid(row=1, column=0, sticky="nsew", padx=16)
        body.columnconfigure(0, weight=1)
        body.columnconfigure(1, weight=0)
        body.rowconfigure(0, weight=1)

        main = tk.Frame(body, bg=self.BG)
        main.grid(row=0, column=0, sticky="nsew", padx=(0, 12))
        main.columnconfigure(0, weight=1)
        main.rowconfigure(1, weight=1)

        # 工具栏
        toolbar = tk.Frame(main, bg=self.BG)
        toolbar.grid(row=0, column=0, sticky="ew", pady=(0, 8))
        for col, (text, cmd) in enumerate((
                ("↶ 左转", lambda: self._rotate(90)),
                ("↷ 右转", lambda: self._rotate(-90)),
                ("镜像", self._toggle_flip),
                ("＋", lambda: self._zoom(1)),
                ("－", lambda: self._zoom(-1)),
                ("适应窗口", self._reset_view))):
            self._button(toolbar, text, cmd).grid(row=0, column=col, padx=(0, 5))
        self.pause_btn = self._button(toolbar, "暂停", self._toggle_pause)
        self.pause_btn.grid(row=0, column=6, padx=(0, 5))
        self._button(toolbar, "保存帧", self._save_frame, primary=True).grid(row=0, column=7)

        # 画面
        self.canvas = tk.Canvas(main, bg="#0b111b", highlightthickness=0)
        self.canvas.grid(row=1, column=0, sticky="nsew")
        self.canvas.bind("<Configure>", lambda e: self._redraw())

        # 指标卡
        cards = tk.Frame(main, bg=self.BG)
        cards.grid(row=2, column=0, sticky="ew", pady=(10, 0))
        self.cards = {}
        for col, (key, title) in enumerate((
                ("fps", "预览 FPS"),
                ("score", "检测分数"),
                ("pinch", "捏合 0~100"),
                ("shape", "R / 孔 / 距"))):
            cards.columnconfigure(col, weight=1, uniform="m")
            card = tk.Frame(cards, bg=self.PANEL)
            card.grid(row=0, column=col, sticky="nsew", padx=(0, 8) if col < 3 else 0)
            self._label(card, title, size=9, color=self.MUTED, bg=self.PANEL).pack(anchor="w", padx=10, pady=(7, 1))
            v = self._label(card, "—", size=17, bold=True, color=self.ACCENT, bg=self.PANEL)
            v.pack(anchor="w", padx=10, pady=(0, 7))
            self.cards[key] = v

        # 详情
        details = tk.Frame(main, bg=self.PANEL)
        details.grid(row=3, column=0, sticky="ew", pady=(10, 0))
        self.detail = self._label(details, "等待 ST 行…", bg=self.PANEL, color=self.MUTED, size=9)
        self.detail.configure(justify="left", anchor="w")
        self.detail.pack(fill="x", padx=10, pady=8)

        # 侧栏
        side = tk.Frame(body, bg=self.PANEL, width=300)
        side.grid(row=0, column=1, sticky="nsew")
        side.grid_propagate(False)
        side.columnconfigure(0, weight=1)
        side.rowconfigure(0, weight=1)
        self.side_canvas = tk.Canvas(side, bg=self.PANEL, width=278, highlightthickness=0)
        self.side_canvas.grid(row=0, column=0, sticky="nsew")
        scroll = tk.Scrollbar(side, orient="vertical", command=self.side_canvas.yview)
        scroll.grid(row=0, column=1, sticky="ns")
        self.side_canvas.configure(yscrollcommand=scroll.set)
        inner = tk.Frame(self.side_canvas, bg=self.PANEL)
        win = self.side_canvas.create_window(0, 0, anchor="nw", window=inner)
        inner.bind("<Configure>", lambda e: self.side_canvas.configure(scrollregion=self.side_canvas.bbox("all")))
        self.side_canvas.bind("<Configure>", lambda e: self.side_canvas.itemconfigure(win, width=e.width))

        self._label(inner, "曝光 / DSP", bg=self.PANEL, bold=True, size=12).pack(anchor="w", padx=14, pady=(12, 2))
        self._label(inner, "拖动立即下发，不用重烧", bg=self.PANEL, size=9, color=self.MUTED).pack(anchor="w", padx=14, pady=(0, 6))
        self._slider(inner, "aec", 16, 900, 500, "auto=0")
        self._slider(inner, "gain", 0, 30, 4, None)
        self._slider(inner, "bright", -2, 2, 0, None)
        self._slider(inner, "contrast", -2, 2, 0, None)

        self._label(inner, "检测", bg=self.PANEL, bold=True, size=12).pack(anchor="w", padx=14, pady=(12, 2))
        self._slider(inner, "thr", 5, 95, 40, None)
        self._slider(inner, "auto", 0, 1, 1, None)
        self._slider(inner, "enh", 0, 1, 1, None)
        self._slider(inner, "dump", 0, 2000, 300, None)

        self._button(inner, "读取当前参数 (status)", lambda: self.worker.send("status")).pack(fill="x", padx=14, pady=(10, 4))
        self._button(inner, "恢复默认", self._reset_params).pack(fill="x", padx=14, pady=(0, 12))
        self._label(inner, "aec 会自动关掉 auto；\n想恢复闭环把 auto 拖回 1。", bg=self.PANEL, size=8, color=self.MUTED).pack(anchor="w", padx=14, pady=(0, 12))

        # 状态栏
        self.status = self._label(root, "就绪", color=self.MUTED, size=9)
        self.status.configure(anchor="w", justify="left")
        self.status.grid(row=2, column=0, sticky="ew", padx=18, pady=(8, 10))

        root.bind("<Escape>", lambda e: self.quit())
        root.bind("q", lambda e: self.quit())
        root.bind("r", lambda e: self._rotate(90))
        root.bind("f", lambda e: self._toggle_flip())
        root.bind("plus", lambda e: self._zoom(1))
        root.bind("minus", lambda e: self._zoom(-1))

        self.root.after(40, self.poll)

    # ---------- 小部件 ----------
    def _label(self, parent, text, size=10, color=None, bg=None, bold=False):
        return tk.Label(parent, text=text, fg=color or self.TEXT, bg=bg or self.BG, bd=0,
                        font=("Microsoft YaHei UI", size, "bold" if bold else "normal"))

    def _button(self, parent, text, cmd, primary=False):
        return tk.Button(parent, text=text, command=cmd, relief="flat", bd=0,
                         bg=self.ACCENT if primary else "#28394c",
                         fg=self.BG if primary else self.TEXT,
                         activebackground="#75e5cd", activeforeground=self.BG,
                         font=("Microsoft YaHei UI", 9), padx=9, pady=5, cursor="hand2")

    def _slider(self, parent, name, lo, hi, init, extra):
        row = tk.Frame(parent, bg=self.PANEL)
        row.pack(fill="x", padx=14, pady=(0, 2))
        self._label(row, name, bg=self.PANEL, size=9).pack(anchor="w")
        v = tk.IntVar(value=init)
        self.vars[name] = v
        val = self._label(row, str(init), bg=self.PANEL, color=self.ACCENT)
        val.configure(width=4, anchor="e")
        val.pack(side="right", padx=(6, 0))
        scale = tk.Scale(row, from_=lo, to=hi, orient="horizontal", variable=v,
                         showvalue=False, resolution=1, sliderlength=16, width=9,
                         bg=self.PANEL, fg=self.TEXT, troughcolor="#2d4055",
                         activebackground=self.ACCENT, highlightthickness=0, bd=0, relief="flat",
                         command=lambda val, n=name, e=extra: self._on_slide(n, val, e))
        scale.pack(fill="x", expand=True, pady=3)
        v.trace_add("write", lambda *a, n=name, lbl=val: lbl.config(text=str(self.vars[n].get())))

    # ---------- 事件 ----------
    def _on_slide(self, name, value, extra):
        v = int(float(value))
        now = time.time()
        if now - self._last_send.get(name, 0) < 0.12:
            self._pending = (name, v, extra)
            return
        self._last_send[name] = now
        self.worker.send(f"{name}={v}")
        if extra:
            self.worker.send(extra)

    def _reset_params(self):
        for n, v in (("aec", 500), ("gain", 4), ("bright", 0), ("contrast", 0),
                     ("thr", 40), ("auto", 1), ("enh", 1), ("dump", 300)):
            if n in self.vars:
                self.vars[n].set(v)
        self.status.config(text="已恢复默认参数")

    def _toggle_pause(self):
        self.paused = not self.paused
        self.pause_btn.config(text="继续" if self.paused else "暂停")

    def _rotate(self, deg):
        self.rot = (self.rot + deg) % 360
        self._redraw()

    def _toggle_flip(self):
        self.flip = not self.flip
        self._redraw()

    def _zoom(self, d):
        self.scale = max(1, min(14, self.scale + d))
        self._redraw()

    def _reset_view(self):
        self.rot = 0
        self.flip = False
        self.scale = self.default_scale
        self._redraw()

    def _save_frame(self):
        if not self.last_img:
            self.status.config(text="还没有画面")
            return
        w, h, gray = self.last_img
        im = Image.frombytes("L", (w, h), gray)
        out = os.path.abspath(os.path.join(os.path.dirname(__file__), "..",
                                           f"frame_{time.strftime('%Y%m%d_%H%M%S')}.png"))
        im.save(out)
        self.status.config(text=f"已保存 {out}")

    # ---------- 轮询 ----------
    def poll(self):
        try:
            while True:
                kind, payload = self.q.get_nowait()
                if kind == 'st':
                    self._on_st(payload)
                elif kind == 'img':
                    self.last_img = payload
                    self._redraw()
                elif kind == 'info':
                    print(payload)
                    self.status.config(text=payload)
                elif kind == 'error':
                    self.status.config(text=payload)
        except queue.Empty:
            pass
        if self._pending:
            name, v, extra = self._pending
            self._pending = None
            self._last_send[name] = time.time()
            self.worker.send(f"{name}={v}")
            if extra:
                self.worker.send(extra)
        self.root.after(40, self.poll)

    def _on_st(self, line):
        d = parse_st(line)
        if not d:
            return
        self.last_st = d
        self.fps_n += 1
        now = time.monotonic()
        if now - self.fps_t >= 1.0:
            self.fps = self.fps_n / (now - self.fps_t)
            self.fps_n = 0
            self.fps_t = now
        self._update_cards(d)
        self.detail.config(text=line)

    def _update_cards(self, d):
        self.cards["fps"].config(text=f"{d.get('fps', 0):.1f}")
        self.cards["score"].config(text=f"{d.get('score', 0):.2f}")
        self.cards["pinch"].config(text=str(d.get('pinch', 0)))
        self.cards["shape"].config(text=f"{d.get('R', 0)}/{d.get('hole', 0)}/{d.get('dist', 0)}")

    # ---------- 渲染 ----------
    def _redraw(self):
        if not self.last_img or self.paused:
            return
        w, h, gray = self.last_img
        im = Image.frombytes("L", (w, h), gray).convert("RGB")
        if self.rot:
            im = im.rotate(-self.rot, expand=True)
        if self.flip:
            im = im.transpose(Image.FLIP_LEFT_RIGHT)
        vw, vh = im.size

        cw, ch = max(1, self.canvas.winfo_width()), max(1, self.canvas.winfo_height())
        factor = min(cw / vw, ch / vh) * 0.96
        factor = max(0.1, factor) * (1.25 ** (self.scale - self.default_scale))
        dw, dh = max(1, int(vw * factor)), max(1, int(vh * factor))
        im = im.resize((dw, dh), Image.Resampling.NEAREST)
        self._photo = ImageTk.PhotoImage(im, master=self.root)

        self.canvas.delete("all")
        ox, oy = (cw - dw) / 2, (ch - dh) / 2
        self.canvas.create_image(ox, oy, anchor="nw", image=self._photo)
        # 画构图引导框：目标手部区域（居中，宽高各 45%）
        # 手要完整放进这个框，且不要贴边——手部检测模型需要“整只手 + 周围背景”。
        gw, gh = dw * 0.45, dh * 0.55
        gx, gy = ox + (dw - gw) / 2, oy + (dh - gh) / 2
        self.canvas.create_rectangle(gx, gy, gx + gw, gy + gh,
                                     outline="#f2cf66", width=1, dash=(6, 4))
        self.canvas.create_text(gx + 4, gy + 4, anchor="nw",
                                text="把手完整放进这个框",
                                fill="#f2cf66", font=("Microsoft YaHei UI", 9))
        self._draw_overlay(ox, oy, dw / vw, dh / vh)

    def _draw_overlay(self, ox, oy, sx, sy):
        d = self.last_st
        if not d:
            return
        box = d.get('box')
        if isinstance(box, list) and len(box) == 4 and box[2] > box[0] and box[3] > box[1]:
            x0, y0, x1, y1 = box
            accepted = d.get('score', 0) >= d.get('thr', 40) / 100.0
            color = self.GOOD if accepted else self.WARN
            self.canvas.create_rectangle(ox + x0 * sx, oy + y0 * sy,
                                         ox + x1 * sx, oy + y1 * sy,
                                         outline=color, width=2,
                                         **({} if accepted else {"dash": (4, 3)}))
            txt = f"{d.get('score', 0):.2f}"
            if d.get('pinch', 0) > 0:
                txt += f"  pinch={d['pinch']}"
            self.canvas.create_text(ox + x0 * sx + 3, oy + y0 * sy + 3, anchor="nw",
                                    text=txt, fill=color, font=("Consolas", 10, "bold"))
        if isinstance(box, list) and len(box) == 4 and d.get('R', 0) > 0:
            cx = ox + (box[0] + box[2]) / 2 * sx
            cy = oy + (box[1] + box[3]) / 2 * sy
            r = d['R'] * sx
            self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r,
                                    outline="#62dcff", width=2)
        line = (f"Y{d.get('y', 0)}  aec{d.get('aec', 0)}  gain{d.get('gain', 0)}  "
                f"thr{d.get('thr', 0)}  auto{d.get('auto', 0)}  "
                f"enh{d.get('enh', 0)}  inf{d.get('inf', 0)}ms")
        self.canvas.create_text(8, self.canvas.winfo_height() - 8, anchor="sw",
                                text=line, fill=self.MUTED, font=("Consolas", 9))

    def quit(self):
        self.worker.stop()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM21')
    ap.add_argument('--baud', type=int, default=921600)
    args = ap.parse_args()
    root = tk.Tk()
    App(root, args.port, args.baud)
    root.mainloop()


if __name__ == '__main__':
    main()
