"""
浴室跌倒守護者：即時監看介面（電腦版，視窗貼在螢幕右側）

AMB82 燒 fall_guard，USB 接電腦。跌倒判斷在 AMB82 上執行，本程式只顯示 AMB82 每幀輸出的
判斷結果（S 行）與點雲。原始資料同時存到 test-data/live_<時間>.txt，可用 fall_rule_sim.py 重播比對。

用法（在 final/SmartPresence 執行）：
    python analysis/fall_gui.py              # 顯示 AMB82 的判斷
    python analysis/fall_gui.py --pc         # 除錯：改由電腦計算（舊韌體 radar_zone 也能用）
"""
import argparse
import glob
import os
import sys
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fall_rule_sim as rule  # noqa: E402

# ---------------- 外觀 ----------------
FONT = 'Microsoft JhengHei UI'
BG = '#0b1220'          # 視窗底色
CARD = '#131c2e'        # 卡片
BORDER = '#22304a'
TEXT = '#e5e7eb'
MUTED = '#8b95a7'
GRID = '#1e293b'

STATE_COLOR = {rule.EMPTY: '#475569', rule.ACTIVE: '#16a34a', rule.SUSPECT: '#f59e0b', rule.ALARM: '#ef4444'}
STATE_TEXT = {rule.EMPTY: '#e2e8f0', rule.ACTIVE: '#ffffff', rule.SUSPECT: '#111827', rule.ALARM: '#ffffff'}
STATE_HINT = {rule.EMPTY: '淋浴區沒有人', rule.ACTIVE: '偵測到有人在活動',
              rule.SUSPECT: '偵測到倒地，確認中…', rule.ALARM: '有人倒地未起身，請立即查看'}
FLOOR_COL, HIGH_COL, MOVE_COL = '#60a5fa', '#4ade80', '#f87171'

HIST_SEC = 30           # 時間軸長度 (s)
TRAIL = 5               # 側視圖保留最近幾幀的點
VIEW_R = (0.0, 2.4)     # 側視圖距離範圍 (m)
VIEW_H = (-0.4, 2.2)    # 側視圖高度範圍 (m)


class RadarReader(threading.Thread):
    """背景執行緒：讀序列埠、組成一幀。
    預設顯示 AMB82（fall_guard 韌體）每幀輸出的判斷結果（S 行），電腦不做判斷；
    pc_mode=True 時改由電腦用 fall_rule_sim.py 計算（舊韌體 radar_zone 或除錯用）。"""

    def __init__(self, port, log_path, pc_mode=False):
        super().__init__(daemon=True)
        self.pc_mode = pc_mode
        self.amb_pending = None        # 同一幀的 S 行（狀態, 地面, 高處, 移動），在 P 行之前送達
        self.amb_seen = False
        self.cur_state = rule.EMPTY    # 目前顯示的狀態（AMB82 的判斷，或 --pc 時電腦的判斷）
        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.log = open(log_path, 'w', encoding='utf-8')
        self.lock = threading.Lock()
        self.det = rule.FallDetector()
        self.frames = deque(maxlen=TRAIL)
        self.hist = deque(maxlen=HIST_SEC * rule.FPS)   # (地面, 高處, 移動, 狀態)
        self.history = [(time.time(), self.det.state)]
        self.state_since = time.time()
        self.n_frames = 0
        self.frame_times = deque(maxlen=20)
        self.feat = (0.0, 0.0, 0)
        self.running = True
        self.t0 = time.time()

    def run(self):
        buf, pts = '', []
        while self.running:
            try:
                buf += self.ser.read(self.ser.in_waiting or 1).decode('ascii', 'ignore')
            except (serial.SerialException, OSError):
                break
            parts = buf.replace('\r', '\n').split('\n')
            buf = parts[-1]
            for line in parts[:-1]:
                line = line.strip()
                if not line:
                    continue
                self.log.write(f'{int((time.time() - self.t0) * 1000)},{line}\n')
                f = line.split(',')
                if f[0] == 'Q' and len(f) >= 6:
                    try:
                        pts.append(tuple(int(f[i]) / 100 for i in (2, 3, 4, 5)))
                    except ValueError:
                        pass
                elif f[0] == 'S' and len(f) >= 7:
                    # S,幀號,狀態碼,狀態名,地面x100,高處x100,移動點(1 秒)
                    try:
                        self.amb_pending = (rule.AMB_STATES[int(f[2])], int(f[4]) / 100, int(f[5]) / 100, int(f[6]))
                        self.amb_seen = True
                    except (ValueError, IndexError):
                        pass
                elif f[0] == 'P':
                    with self.lock:
                        if self.pc_mode:
                            s, fl, hi, mv = self.det.update(*rule.frame_features(pts))
                        elif self.amb_pending is not None:
                            s, fl, hi, mv = self.amb_pending
                            self.amb_pending = None
                        else:              # 這一幀沒有收到 AMB82 的判斷：維持上一個狀態
                            s, (fl, hi, mv) = self.history[-1][1], self.feat
                        self.feat = (fl, hi, mv)
                        self.cur_state = s
                        self.frames.append(pts)
                        self.hist.append((fl, hi, mv, s))
                        self.n_frames += 1
                        self.frame_times.append(time.time())
                        if s != self.history[-1][1]:
                            self.history.append((time.time(), s))
                            self.state_since = time.time()
                    pts = []

    def reset(self):
        """清除事件紀錄（電腦計算模式時也重設狀態機；AMB82 的狀態只能按板子 RESET 重設）。"""
        with self.lock:
            if self.pc_mode:
                self.det = rule.FallDetector()
            self.history = [(time.time(), self.history[-1][1] if not self.pc_mode else self.det.state)]
            self.state_since = time.time()

    def stop(self):
        self.running = False
        try:
            self.ser.close()
        finally:
            self.log.close()


def rounded(c, x0, y0, x1, y1, r, **kw):
    """在 Canvas 上畫圓角矩形。"""
    pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1,
           x1 - r, y1, x0 + r, y1, x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
    return c.create_polygon(pts, smooth=True, **kw)


def card(parent, title=None, legend=()):
    """深色卡片：回傳 (外框, 內容區, 右上角文字 Label)。legend = [(文字, 顏色), ...]"""
    outer = tk.Frame(parent, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
    head = None
    if title:
        hf = tk.Frame(outer, bg=CARD)
        hf.pack(fill='x', padx=12, pady=(10, 4))
        tk.Label(hf, text=title, font=(FONT, 10, 'bold'), bg=CARD, fg=TEXT).pack(side='left')
        for text, col in reversed(legend):
            tk.Label(hf, text=text, font=(FONT, 8), bg=CARD, fg=MUTED).pack(side='right', padx=(0, 8))
            tk.Label(hf, text='●', font=(FONT, 8), bg=CARD, fg=col).pack(side='right')
        head = tk.Label(hf, text='', font=(FONT, 8), bg=CARD, fg=MUTED)
        head.pack(side='right')
    body = tk.Frame(outer, bg=CARD)
    body.pack(fill='both', expand=True, padx=12, pady=(0, 10))
    return outer, body, head


class App:
    def __init__(self, root, reader, log_path):
        self.root, self.r, self.log_path = root, reader, log_path
        self.blink = False
        root.title('浴室跌倒守護者')
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        w, h = 470, sh - 80
        root.geometry(f'{w}x{h}+{sw - w - 8}+0')
        root.configure(bg=BG)
        root.protocol('WM_DELETE_WINDOW', self.close)

        main = tk.Frame(root, bg=BG)
        main.pack(fill='both', expand=True, padx=14, pady=12)

        # ---- 標題列 ----
        top = tk.Frame(main, bg=BG)
        top.pack(fill='x')
        tk.Label(top, text='浴室跌倒守護者', font=(FONT, 15, 'bold'), bg=BG, fg=TEXT).pack(side='left')
        self.conn = tk.Label(top, text='', font=(FONT, 9), bg=BG, fg=MUTED)
        self.conn.pack(side='right')
        tk.Label(main, text='毫米波雷達即時監看　·　不使用攝影機　·　AMB82 邊緣運算', font=(FONT, 9), bg=BG, fg=MUTED,
                 anchor='w').pack(fill='x', pady=(0, 10))

        # ---- 狀態卡 ----
        self.state_cv = tk.Canvas(main, height=136, bg=BG, highlightthickness=0)
        self.state_cv.pack(fill='x')

        # ---- 三個數值卡 ----
        mrow = tk.Frame(main, bg=BG)
        mrow.pack(fill='x', pady=10)
        self.metrics = []
        for i, (name, col, scale) in enumerate((('地面點', FLOOR_COL, 3), ('高處點', HIGH_COL, 3),
                                                ('移動點 / 秒', MOVE_COL, 40))):
            f = tk.Frame(mrow, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
            f.grid(row=0, column=i, sticky='nsew', padx=(0 if i == 0 else 8, 0))
            mrow.grid_columnconfigure(i, weight=1, uniform='m')
            tk.Label(f, text=name, font=(FONT, 9), bg=CARD, fg=MUTED, anchor='w').pack(fill='x', padx=10, pady=(8, 0))
            v = tk.Label(f, text='0', font=(FONT, 20, 'bold'), bg=CARD, fg=col, anchor='w')
            v.pack(fill='x', padx=10)
            bar = tk.Canvas(f, height=6, bg=CARD, highlightthickness=0)
            bar.pack(fill='x', padx=10, pady=(2, 10))
            self.metrics.append((v, bar, col, scale))

        # ---- 側視圖 ----
        c1, b1, _ = card(main, '側視圖', [('移動點', MOVE_COL), ('靜止點', '#e2e8f0')])
        c1.pack(fill='x')
        self.side = tk.Canvas(b1, height=230, bg=CARD, highlightthickness=0)
        self.side.pack(fill='x')

        # ---- 時間軸 ----
        c2, b2, _ = card(main, f'最近 {HIST_SEC} 秒', [('地面', FLOOR_COL), ('高處', HIGH_COL), ('移動', MOVE_COL)])
        c2.pack(fill='x', pady=10)
        self.tl = tk.Canvas(b2, height=120, bg=CARD, highlightthickness=0)
        self.tl.pack(fill='x')

        # ---- 底部（先放，確保不會被事件紀錄擠出視窗）----
        bot = tk.Frame(main, bg=BG)
        bot.pack(side='bottom', fill='x', pady=(10, 0))

        # ---- 事件紀錄 ----
        c3, b3, self.log_head = card(main, '事件紀錄')
        c3.pack(fill='both', expand=True)
        self.histbox = tk.Listbox(b3, font=(FONT, 10), bg=CARD, fg=TEXT, borderwidth=0, highlightthickness=0,
                                  selectbackground=CARD, selectforeground=TEXT, activestyle='none', height=4)
        self.histbox.pack(fill='both', expand=True)
        tk.Button(bot, text='清除紀錄', font=(FONT, 10, 'bold'), bg='#334155', fg=TEXT, activebackground='#475569',
                  activeforeground=TEXT, relief='flat', padx=14, pady=4, cursor='hand2',
                  command=self.r.reset).pack(side='left')
        self.file_lbl = tk.Label(bot, text=f'記錄檔　{os.path.basename(log_path)}', font=(FONT, 8), bg=BG, fg=MUTED)
        self.file_lbl.pack(side='right')

        self.tick = 0
        self.update()

    # ---------- 狀態卡 ----------
    def draw_state(self, state, since, source):
        c = self.state_cv
        c.delete('all')
        W, H = c.winfo_width(), c.winfo_height()
        col = STATE_COLOR[state]
        if state == rule.ALARM and self.blink:
            col = '#b91c1c'
        rounded(c, 1, 1, W - 1, H - 1, 18, fill=col, outline='')
        fg = STATE_TEXT[state]
        c.create_text(22, 26, text='目前狀態', anchor='w', font=(FONT, 10), fill=fg)
        c.create_text(22, 66, text=state, anchor='w', font=(FONT, 32, 'bold'), fill=fg)
        c.create_text(W - 22, 26, text=f'{since:4.1f} 秒', anchor='e', font=(FONT, 10), fill=fg)
        c.create_text(22, 106, text=STATE_HINT[state], anchor='w', font=(FONT, 10), fill=fg)
        c.create_text(W - 22, 106, text=source, anchor='e', font=(FONT, 9), fill=fg)
        if state == rule.SUSPECT:      # 倒數進度條
            total = rule.T_ALARM / rule.FPS
            frac = min(1.0, since / total)
            x0, x1, y = W * 0.55, W - 22, 72
            rounded(c, x0, y - 6, x1, y + 6, 6, fill='#fcd34d', outline='')
            if frac > 0.02:
                rounded(c, x0, y - 6, x0 + (x1 - x0) * frac, y + 6, 6, fill='#b45309', outline='')
            c.create_text(x1, y + 20, text=f'{max(0.0, total - since):.1f} 秒後警報', anchor='e',
                          font=(FONT, 10, 'bold'), fill=fg)

    # ---------- 數值卡 ----------
    def draw_metrics(self, fl, hi, mv):
        for (lbl, bar, col, scale), val, fmt in zip(self.metrics, (fl, hi, mv), ('{:.2f}', '{:.2f}', '{:d}')):
            lbl.config(text=fmt.format(val))
            bar.delete('all')
            W = bar.winfo_width()
            rounded(bar, 0, 0, W, 6, 3, fill=GRID, outline='')
            frac = min(1.0, val / scale)
            if frac > 0.02:
                rounded(bar, 0, 0, max(6, W * frac), 6, 3, fill=col, outline='')

    # ---------- 側視圖 ----------
    def side_xy(self, rng, h):
        W, H = self.side.winfo_width(), self.side.winfo_height()
        L, R, T, B = 34, 6, 6, 20
        x = L + (rng - VIEW_R[0]) / (VIEW_R[1] - VIEW_R[0]) * (W - L - R)
        y = T + (VIEW_H[1] - h) / (VIEW_H[1] - VIEW_H[0]) * (H - T - B)
        return x, y

    def draw_side(self, frames):
        c = self.side
        c.delete('all')
        # 格線
        for hm in (0.5, 1.0, 1.5, 2.0):
            x0, y = self.side_xy(VIEW_R[0], hm)
            x1, _ = self.side_xy(VIEW_R[1], hm)
            c.create_line(x0, y, x1, y, fill=GRID)
            c.create_text(x0 - 6, y, text=f'{hm:.1f}', anchor='e', font=(FONT, 8), fill=MUTED)
        for rm in (0.5, 1.0, 1.5, 2.0):
            x, y = self.side_xy(rm, VIEW_H[0])
            c.create_text(x, y + 3, text=f'{rm:.1f} m', anchor='n', font=(FONT, 8), fill=MUTED)
        # 區域
        x0, y0 = self.side_xy(rule.RANGE_MIN, rule.HIGH_TOP)
        x1, y1 = self.side_xy(rule.RANGE_MAX, rule.HIGH_BOTTOM)
        c.create_rectangle(x0, y0, x1, y1, fill='#12301f', outline='')
        c.create_text(x1 - 6, y0 + 4, text='站立區', anchor='ne', font=(FONT, 8), fill='#4ade80')
        x0, y0 = self.side_xy(rule.RANGE_MIN, rule.FLOOR_TOP)
        x1, y1 = self.side_xy(rule.RANGE_MAX, rule.FLOOR_BOTTOM)
        c.create_rectangle(x0, y0, x1, y1, fill='#132a4d', outline='')
        c.create_text(x1 - 6, y0 + 4, text='地面區', anchor='ne', font=(FONT, 8), fill='#60a5fa')
        # 地板
        fx0, fy = self.side_xy(VIEW_R[0], 0)
        fx1, _ = self.side_xy(VIEW_R[1], 0)
        c.create_line(fx0, fy, fx1, fy, fill='#64748b', width=2)
        # 雷達
        rx, ry = self.side_xy(0.0, rule.H0)
        rounded(c, rx - 2, ry - 12, rx + 8, ry + 12, 3, fill='#e2e8f0', outline='')
        c.create_line(rx + 3, ry + 12, rx + 3, fy, fill='#475569', width=2)
        c.create_text(rx + 12, ry - 14, text='雷達', anchor='w', font=(FONT, 8), fill=MUTED)
        # 點（越舊越淡）
        mv_cols = ['#f87171', '#dc6b6b', '#a95656', '#774343', '#4a3036']
        st_cols = ['#e2e8f0', '#a3adbd', '#6b7689', '#465166', '#2c3649']
        n = len(frames)
        for i, pts in enumerate(frames):
            age = min(4, n - 1 - i)
            for x, y, z, v in pts:
                if abs(z) > rule.SIDE_HALF:
                    continue
                h = rule.H0 + x
                if not (VIEW_R[0] <= y <= VIEW_R[1] and VIEW_H[0] <= h <= VIEW_H[1]):
                    continue
                px, py = self.side_xy(y, h)
                if rule.BACKGROUND is not None and rule.BACKGROUND.is_bg(x, y, z, v):
                    col, r = '#334155', 2
                elif v != 0:
                    col, r = mv_cols[age], 4 if age == 0 else 3
                else:
                    col, r = st_cols[age], 3.5 if age == 0 else 2.5
                if age == 0 and v != 0:
                    c.create_oval(px - 8, py - 8, px + 8, py + 8, fill='', outline='#7f1d1d')
                c.create_oval(px - r, py - r, px + r, py + r, fill=col, outline='')

    # ---------- 時間軸 ----------
    def draw_timeline(self, hist):
        c = self.tl
        c.delete('all')
        W, H = c.winfo_width(), c.winfo_height()
        L, R, T, B = 2, 2, 4, 26
        n = HIST_SEC * rule.FPS
        ph = H - T - B
        xs = lambda i: L + (n - len(hist) + i) / n * (W - L - R)  # noqa: E731
        for k in (1, 2, 3):
            y = T + ph - k / 3 * ph
            c.create_line(L, y, W - R, y, fill=GRID)
        # 地面門檻
        y = T + ph - rule.FLOOR_ON / 3 * ph
        c.create_line(L, y, W - R, y, fill='#1d4ed8', dash=(3, 4))
        # 移動點柱
        for i, (_, _, mv, _) in enumerate(hist):
            if mv:
                x = xs(i)
                c.create_line(x, T + ph, x, T + ph - min(mv, 40) / 40 * ph, fill='#7f2a2a', width=2)
        # 地面 / 高處線
        for idx, col in ((1, HIGH_COL), (0, FLOOR_COL)):
            pts = []
            for i, rec in enumerate(hist):
                pts += [xs(i), T + ph - min(rec[idx], 3) / 3 * ph]
            if len(pts) >= 4:
                c.create_line(*pts, fill=col, width=2, smooth=True)
        # 狀態色帶
        y0 = H - B + 6
        for i, (_, _, _, s) in enumerate(hist):
            x = xs(i)
            c.create_line(x, y0, x, y0 + 7, fill=STATE_COLOR[s], width=2)
        c.create_text(L, H, text=f'-{HIST_SEC} s', anchor='sw', font=(FONT, 8), fill=MUTED)
        c.create_text(W - R, H, text='現在', anchor='se', font=(FONT, 8), fill=MUTED)

    # ---------- 更新 ----------
    def update(self):
        r = self.r
        with r.lock:
            state = r.cur_state
            since = time.time() - r.state_since
            fl, hi, mv = r.feat
            frames = list(r.frames)
            hist = list(r.hist)
            history = list(r.history)
            ft = list(r.frame_times)
            amb_seen = r.amb_seen
        fps = (len(ft) - 1) / (ft[-1] - ft[0]) if len(ft) > 1 and ft[-1] > ft[0] else 0
        alive = r.is_alive() and ft and time.time() - ft[-1] < 2

        if r.pc_mode:
            source = '判斷來源：電腦（除錯模式）'
        elif amb_seen:
            source = '判斷來源：AMB82 板上運算'
        else:
            source = '⚠ 沒有收到 AMB82 判斷，請燒錄 fall_guard'
        self.tick += 1
        self.blink = state == rule.ALARM and (self.tick // 4) % 2 == 1
        self.draw_state(state, since, source)
        self.draw_metrics(fl, hi, mv)     # mv 已是最近 1 秒的移動點總數
        self.draw_side(frames)
        self.draw_timeline(hist)
        self.conn.config(text=f'● 已連線　{fps:.0f} fps' if alive else '● 等待雷達資料…',
                         fg='#4ade80' if alive else '#f59e0b')

        if self.histbox.size() != len(history):
            self.histbox.delete(0, 'end')
            for t, s in reversed(history[-80:]):
                self.histbox.insert('end', f'  ●  {time.strftime("%H:%M:%S", time.localtime(t))}　　{s}')
                self.histbox.itemconfig('end', fg=STATE_COLOR[s] if s != rule.EMPTY else MUTED)
            n_alarm = sum(1 for _, s in history if s == rule.ALARM)
            self.log_head.config(text=f'警報 {n_alarm} 次' if n_alarm else '')
        self.root.after(100, self.update)

    def close(self):
        self.r.stop()
        self.root.destroy()
        print('已存檔：', self.log_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM9')
    ap.add_argument('--pc', action='store_true', help='改由電腦計算（舊韌體 radar_zone 或除錯用）')
    ap.add_argument('--bg', help='電腦計算時的背景遮罩：空房間錄音，可用萬用字元')
    a = ap.parse_args()
    if a.bg:
        rule.BACKGROUND = rule.Background(rule.load(sorted(glob.glob(a.bg))[-1])[1])

    root_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    log_path = os.path.abspath(os.path.join(root_dir, 'test-data', time.strftime('live_%Y%m%d-%H%M%S.txt')))
    root = tk.Tk()
    try:
        reader = RadarReader(a.port, log_path, pc_mode=a.pc)
    except serial.SerialException as e:
        root.withdraw()
        messagebox.showerror('浴室跌倒守護者', f'無法開啟 {a.port}：\n{e}\n\n確認 AMB82 有接上，而且沒有其他程式（例如舊的監看視窗）在用這個序列埠。')
        return
    reader.start()
    App(root, reader, log_path)
    root.mainloop()


if __name__ == '__main__':
    main()
