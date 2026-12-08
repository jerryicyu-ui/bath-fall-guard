"""
浴室跌倒守護者：即時測試（電腦版）

AMB82 燒 radar_zone，USB 接電腦。本程式讀 AMB82 傳來的點雲，用 fall_rule_sim.py 的同一套
規則即時判斷，畫面以顏色顯示狀態。原始資料同時存到 test-data/live_<時間>.txt，之後可重播。

用法（在 final/SmartPresence 執行）：
    python analysis/fall_live.py                 # 預設 COM9
    python analysis/fall_live.py --port COM9 --bg "test-data/dataset/empty_*.txt"
按 Ctrl+C 結束。
"""
import argparse
import glob
import os
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fall_rule_sim as rule  # noqa: E402

COLORS = {rule.EMPTY: '\033[100m\033[97m', rule.ACTIVE: '\033[42m\033[30m',
          rule.SUSPECT: '\033[43m\033[30m', rule.ALARM: '\033[41m\033[97m'}
RESET = '\033[0m'


def draw(state, since, f, hi, mv, frames, history):
    c = COLORS[state]
    w = 60
    out = ['\033[H\033[2J']
    out.append(c + ' ' * w + RESET)
    out.append(c + f'   {state}   （{since:5.1f} 秒）'.ljust(w - 8) + RESET)
    out.append(c + ' ' * w + RESET)
    out.append('')
    out.append(f'  地面點 {f:4.2f}/幀   高處點 {hi:4.2f}/幀   移動點(1s) {mv:3d}   幀數 {frames}')
    out.append('')
    out.append('  最近狀態變化：')
    for t, s in history[-6:]:
        out.append(f'    {time.strftime("%H:%M:%S", time.localtime(t))}  {s}')
    out.append('')
    out.append('  Ctrl+C 結束')
    sys.stdout.write('\n'.join(out) + '\n')
    sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM9')
    ap.add_argument('--bg', help='空房間錄音（建立背景遮罩），可用萬用字元')
    a = ap.parse_args()

    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
    if a.bg:
        bg_path = sorted(glob.glob(a.bg))[-1]
        rule.BACKGROUND = rule.Background(rule.load(bg_path)[1])
        print('背景遮罩：', os.path.basename(bg_path))

    os.system('')  # 讓 Windows 終端機支援 ANSI 顏色
    log_path = os.path.join(root, 'test-data', time.strftime('live_%Y%m%d-%H%M%S.txt'))
    log = open(log_path, 'w', encoding='utf-8')
    ser = serial.Serial(a.port, 115200, timeout=0.05)

    det = rule.FallDetector()
    t0 = time.time()
    buf = ''
    pts = []
    frames = 0
    state_since = time.time()
    history = [(time.time(), det.state)]
    feat = (0.0, 0.0, 0)
    last_draw = 0
    try:
        while True:
            buf += ser.read(ser.in_waiting or 1).decode('ascii', 'ignore')
            parts = buf.replace('\r', '\n').split('\n')
            buf = parts[-1]
            for line in parts[:-1]:
                line = line.strip()
                if not line:
                    continue
                log.write(f'{int((time.time() - t0) * 1000)},{line}\n')
                f = line.split(',')
                if f[0] == 'Q' and len(f) >= 6:
                    try:
                        pts.append(tuple(int(f[i]) / 100 for i in (2, 3, 4, 5)))
                    except ValueError:
                        pass
                elif f[0] == 'P':      # 一幀結束
                    s, fl, hi, mv = det.update(*rule.frame_features(pts))
                    feat = (fl, hi, mv)
                    pts = []
                    frames += 1
                    if s != history[-1][1]:
                        history.append((time.time(), s))
                        state_since = time.time()
            if time.time() - last_draw > 0.3:
                last_draw = time.time()
                draw(det.state, time.time() - state_since, *feat, frames, history)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        log.close()
        print(RESET + f'\n已存檔：{log_path}')


if __name__ == '__main__':
    main()
