"""
浴室跌倒守護者：跌倒判斷規則（電腦重播版）

把 radar_log.ps1 錄下的資料逐幀餵進狀態機，模擬 AMB82 上的判斷結果。
規則與之後移植到 AMB82 的版本相同，參數都在下方 PARAMETERS 區。

用法：
    python analysis/fall_rule_sim.py                       # 重播 test-data/dataset/*.txt
    python analysis/fall_rule_sim.py path/to/file.txt -v   # 單一檔案，印出每秒特徵

安裝方式：雷達板轉 90°，離地 H0 公尺，所以雷達座標的 x 軸是垂直方向（高度 = H0 + x），
z 軸是左右方向，y 是距離。
"""
import glob
import os
import sys
from collections import deque

# ---------------- PARAMETERS ----------------
H0 = 0.60                 # 雷達離地高度 (m)
RANGE_MIN, RANGE_MAX = 0.5, 2.0   # 淋浴區（墊子）距離範圍 (m)
SIDE_HALF = 0.8           # 左右範圍 ±m
FLOOR_BOTTOM, FLOOR_TOP = -0.30, 0.30   # 地面點的高度範圍 (m)（含少許地面以下的反射）
HIGH_BOTTOM, HIGH_TOP = 0.90, 1.90      # 高處點：站著時上半身的高度範圍 (m)；
                                        # 上限排除牆面、天花板等 2 m 以上的固定反射

FPS = 10                  # 雷達每秒 10 幀
WIN = 1 * FPS             # 特徵平滑視窗：1 秒

PRESENCE_HIGH = 0.2       # 高處點平均 > 此值 → 有人站著
PRESENCE_MOVE = 2         # 1 秒內移動點 >= 此值 → 有人在動
BURST_MOVE = 10           # 1 秒內移動點 >= 此值 → 一陣大動作（可能是倒下）
BURST_MEMORY = 5 * FPS    # 大動作之後 5 秒內出現地面點，才算疑似跌倒
FLOOR_ON = 0.5            # 地面點平均 >= 此值 → 地上有人
HIGH_WIN = 2 * FPS        # 判斷「身體已經不在高處」用較長的視窗：
HIGH_OFF = 0.05           # 最近 2 秒高處點平均 <= 此值 → 沒有站著也沒有蹲著
                          # （蹲著時高處點約 0.3–0.6/幀但很稀疏，1 秒視窗會偶爾全空而誤判；躺著時一直是 0）
GETUP_HIGH = 0.4          # 高處點平均 > 此值 → 站起來了
FLOOR_CONFIRM = 0.3       # 疑似跌倒期間地面點平均 >= 此值 → 確認跌倒（躺著時點很稀疏，會短暫掉到 0）
T_ALARM = 3 * FPS         # 疑似跌倒持續 T 秒 → 警報（展示用 3 s；實際浴室建議 30–60 s）
T_LONG_LIE = 30 * FPS     # 沒看到倒下動作，但地上有人且沒站起來超過此時間 → 也警報
T_EMPTY = 3 * FPS         # 沒有任何人的跡象超過此時間 → 回到無人
                          # （錄音中人在場時最長約 1.8 s 看不到點，蹲著不動時；警報狀態不會變無人）

# 靜態背景遮罩（用空房間的錄音建立）
BG_CELL_RANGE = 0.10      # 格子大小：距離方向 (m)
BG_CELL_HEIGHT = 0.10     # 格子大小：高度方向 (m)
BG_CELL_SIDE = 0.20       # 格子大小：左右方向 (m)
BG_OCCUPANCY = 0.05       # 空房間時，某格出現點的幀比例 >= 此值 → 視為背景
BG_DILATE = 1             # 背景格向外擴張幾格（容許點位置的小幅抖動）
# --------------------------------------------

EMPTY, ACTIVE, SUSPECT, ALARM = '無人', '活動中', '疑似跌倒', '跌倒警報'


def cell(x, y, z):
    return (int((y) // BG_CELL_RANGE), int((H0 + x) // BG_CELL_HEIGHT), int(z // BG_CELL_SIDE))


class Background:
    """空房間時常出現點的格子 = 背景。只用靜止點（v = 0）建立，套用時也只遮靜止點，
    所以人在背景格子裡移動仍然看得到。"""

    def __init__(self, empty_frames):
        counts = {}
        for _, pts in empty_frames:
            for c in {cell(x, y, z) for x, y, z, v in pts if v == 0}:
                counts[c] = counts.get(c, 0) + 1
        n = max(1, len(empty_frames))
        core = {c for c, k in counts.items() if k / n >= BG_OCCUPANCY}
        d = BG_DILATE
        self.cells = {(a + i, b + j, c + k) for a, b, c in core
                      for i in range(-d, d + 1) for j in range(-d, d + 1) for k in range(-d, d + 1)}
        self.core = len(core)

    def is_bg(self, x, y, z, v):
        return v == 0 and cell(x, y, z) in self.cells


BACKGROUND = None


def _cm(m):
    return int(round(m * 100))


def frame_features(points):
    """一幀的特徵：(地面點數, 高處點數, 移動點數)。
    比較全部用整數公分，與 AMB82 韌體（fall_guard.ino）的計算逐位一致。"""
    floor = high = moving = 0
    h0, rmin, rmax, side = _cm(H0), _cm(RANGE_MIN), _cm(RANGE_MAX), _cm(SIDE_HALF)
    fb, ft, hb, ht = _cm(FLOOR_BOTTOM), _cm(FLOOR_TOP), _cm(HIGH_BOTTOM), _cm(HIGH_TOP)
    for x, y, z, v in points:
        xc, yc, zc, vc = _cm(x), _cm(y), _cm(z), _cm(v)
        if not (rmin <= yc <= rmax and -side <= zc <= side):
            continue
        if BACKGROUND is not None and BACKGROUND.is_bg(x, y, z, v):
            continue
        h = h0 + xc
        if fb <= h < ft:
            floor += 1
        elif hb <= h < ht:
            high += 1
        if vc != 0:
            moving += 1
    return floor, high, moving


class FallDetector:
    def __init__(self):
        self.state = EMPTY
        self.floor_w = deque(maxlen=WIN)
        self.high_w = deque(maxlen=WIN)
        self.high_long = deque(maxlen=HIGH_WIN)
        self.move_w = deque(maxlen=WIN)
        self.since_burst = 10 ** 9
        self.since_presence = 10 ** 9
        self.suspect_frames = 0
        self.floor_frames = 0      # 地上有人、沒站著的連續幀數（不需要倒下動作）
        self.suspect_floor_sum = 0.0

    def update(self, floor, high, moving):
        self.floor_w.append(floor)
        self.high_w.append(high)
        self.high_long.append(high)
        self.move_w.append(moving)
        f = sum(self.floor_w) / len(self.floor_w)
        hi = sum(self.high_w) / len(self.high_w)
        hi_long = sum(self.high_long) / len(self.high_long)
        mv = sum(self.move_w)

        self.since_burst = 0 if mv >= BURST_MOVE else self.since_burst + 1
        # 進場用較嚴格的條件；判斷「離開」則只要 1 秒內還有任何人的點就算還在
        # （躺著時點很稀疏，地面點會短暫掉到接近 0）
        present = hi > PRESENCE_HIGH or mv >= PRESENCE_MOVE or f >= FLOOR_ON
        anything = f > 0 or hi > 0 or mv > 0
        self.since_presence = 0 if anything else self.since_presence + 1
        on_floor = f >= FLOOR_ON and hi_long <= HIGH_OFF
        self.floor_frames = self.floor_frames + 1 if on_floor else 0

        s = self.state
        if s == EMPTY:
            if present:
                s = ACTIVE
        elif s == ACTIVE:
            if on_floor and self.since_burst <= BURST_MEMORY:
                s = SUSPECT
                self.suspect_frames = 0
                self.suspect_floor_sum = 0.0
            elif self.floor_frames >= T_LONG_LIE:
                s = ALARM
            elif self.since_presence >= T_EMPTY:
                s = EMPTY
        elif s == SUSPECT:
            self.suspect_frames += 1
            self.suspect_floor_sum += f
            if hi > GETUP_HIGH:
                s = ACTIVE                       # 站起來了
            elif self.since_presence >= T_EMPTY:
                s = EMPTY                        # 所有點都消失：人走出去了
            elif self.suspect_frames >= T_ALARM:
                # 整段疑似期間地面點平均夠多才警報（容許中間短暫掉點）
                if self.suspect_floor_sum / self.suspect_frames >= FLOOR_CONFIRM:
                    s = ALARM
                else:
                    s = ACTIVE
        elif s == ALARM:
            if hi > GETUP_HIGH:
                s = ACTIVE
        self.state = s
        return s, f, hi, mv


def load(path, with_frame_no=False):
    """回傳 (meta dict, [(t秒, [points])], markers)；with_frame_no=True 時每項為 (t秒, [points], 幀號)。"""
    meta, frames, order, ftime, marks = {}, {}, [], {}, []
    for line in open(path, 'rb').read().decode('utf-8-sig', 'ignore').split('\n'):
        line = line.replace('\r', '').strip()
        if line.startswith('#'):
            for kv in line[1:].strip().split(','):
                if '=' in kv:
                    k, v = kv.split('=', 1)
                    meta[k] = v
            continue
        f = line.split(',')
        if len(f) >= 3 and f[1] == 'M':
            marks.append((int(f[0]) / 1000, f[2]))
        elif len(f) >= 7 and f[1] == 'Q':
            fr = int(f[2])
            if fr not in frames:
                frames[fr] = []
                order.append(fr)
                ftime[fr] = int(f[0]) / 1000
            frames[fr].append(tuple(int(f[i]) / 100 for i in (3, 4, 5, 6)))
        elif len(f) >= 8 and f[1] == 'P':
            fr = int(f[3])
            if fr not in frames:
                frames[fr] = []
                order.append(fr)
            ftime[fr] = int(f[0]) / 1000    # P 行在該幀所有點之後
    order.sort()
    if with_frame_no:
        return meta, [(ftime[fr], frames[fr], fr) for fr in order], marks
    return meta, [(ftime[fr], frames[fr]) for fr in order], marks


AMB_STATES = [EMPTY, ACTIVE, SUSPECT, ALARM]   # fall_guard.ino 的狀態碼 0–3


def load_amb(path):
    """AMB82（fall_guard 韌體）輸出的 S 行：{幀號: 狀態}。舊的 radar_zone 紀錄沒有 S 行。"""
    amb = {}
    for line in open(path, 'rb').read().decode('utf-8-sig', 'ignore').split('\n'):
        f = line.replace('\r', '').strip().split(',')
        if len(f) >= 4 and f[1] == 'S':
            try:
                amb[int(f[2])] = AMB_STATES[int(f[3])]
            except (ValueError, IndexError):
                pass
    return amb


def run(path, verbose=False):
    meta, frames, marks = load(path, with_frame_no=True)
    amb = load_amb(path)
    det = FallDetector()
    transitions = []
    prev = det.state
    last_sec = -1
    same = total = 0
    mismatch_at = []
    for t, pts, fr in frames:
        s, f, hi, mv = det.update(*frame_features(pts))
        if fr in amb:
            total += 1
            if amb[fr] == s:
                same += 1
            elif len(mismatch_at) < 5:
                mismatch_at.append(f'{t:.1f}s 電腦={s} AMB82={amb[fr]}')
        if s != prev:
            transitions.append((t, s))
            prev = s
        if verbose and int(t) != last_sec:
            last_sec = int(t)
            print(f'  t={t:5.1f}s  地面={f:4.2f}  高處={hi:4.2f}  移動(1s)={mv:3d}  {s}')
    cls = meta.get('class', '?')
    alarm_t = next((t for t, s in transitions if s == ALARM), None)
    cue = next((t for t, k in marks if k == 'cue_fall'), None)
    should_alarm = cls in ('fall', 'lie')
    ok = (alarm_t is not None) == should_alarm
    line = f'{os.path.basename(path)[:36]:36s} 類別={cls:5s} '
    line += f'警報={"有" if alarm_t is not None else "無"}'
    if alarm_t is not None:
        line += f' @ {alarm_t:4.1f}s'
        if cue is not None:
            line += f'（提示後 {alarm_t - cue:4.1f}s）'
    line += f'  {"OK" if ok else "錯誤"}'
    print(line)
    print('    狀態變化：' + ' → '.join(f'{s}@{t:.1f}s' for t, s in transitions) if transitions else '    狀態變化：無')
    if total:
        print(f'    AMB82 vs 電腦：{same}/{total} 幀判斷相同（{same / total:.1%}）'
              + ('' if not mismatch_at else '；不同處：' + '、'.join(mismatch_at)))
    return ok


if __name__ == '__main__':
    argv = sys.argv[1:]
    if '--bg' in argv:      # --bg <空房間錄音>：先建立背景遮罩
        i = argv.index('--bg')
        bg_path = sorted(glob.glob(argv[i + 1]))[-1]
        BACKGROUND = Background(load(bg_path)[1])
        print(f'背景遮罩：{os.path.basename(bg_path)}，{BACKGROUND.core} 格背景'
              f'（擴張後 {len(BACKGROUND.cells)} 格）\n')
        del argv[i:i + 2]
    args = [a for a in argv if a != '-v']
    verbose = '-v' in argv
    if not args:
        here = os.path.dirname(os.path.abspath(__file__))
        args = [os.path.join(here, '..', 'test-data', 'dataset', '*.txt')]
    files = sorted(p for a in args for p in glob.glob(a))
    results = [run(p, verbose) for p in files]
    print(f'\n{sum(results)}/{len(results)} 段結果符合預期'
          '（fall、lie 應警報；empty、stand、squat 不應警報）')
