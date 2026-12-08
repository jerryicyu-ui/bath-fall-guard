"""
各姿勢錄音的特徵統計（用 fall_rule_sim.py 的最終特徵計算方式，不扣背景）：
地面點／幀、高處點／幀、移動點／幀，以及「2 秒視窗內高處點平均 <= HIGH_OFF」的時間比例
（狀態機判斷「身體已不在高處」的條件，也是區分蹲與躺的關鍵）。

    python analysis/posture_table.py
"""
import glob
import os
import sys
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fall_rule_sim as rule  # noqa: E402

root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'test-data')
# (名稱, 檔案, 開始秒, 結束秒)：跳過開頭走位的時間
SEG = [
    ('無人', 'dataset/empty_*.txt', 2, 60),
    ('站立不動', 'dataset/stand_1.2m_A_t1_*.txt', 2, 60),
    ('蹲下不動', 'dataset/squat_*.txt', 2, 60),
    ('躺在地上', 'dataset/lie_*.txt', 2, 60),
    ('跌倒後躺著（fall t1）', 'dataset/fall_1.2m_A_t1_*.txt', 18, 38),
    ('跌倒後躺著（fall t2）', 'dataset/fall_1.2m_A_t2_*.txt', 28, 49),
]

print('| 情境 | 幀數 | 地面點／幀 | 高處點／幀 | 移動點／幀 | 2 秒內高處無點的時間比例 |')
for name, pat, t0, t1 in SEG:
    path = sorted(glob.glob(os.path.join(root, pat)))[-1]
    _, frames, _ = rule.load(path)
    win = deque(maxlen=rule.HIGH_WIN)
    n = fl = hi = mv = off = 0
    for t, pts in frames:
        f, h, m = rule.frame_features(pts)
        win.append(h)
        if not (t0 <= t < t1):
            continue
        n += 1
        fl += f; hi += h; mv += m
        off += (sum(win) / len(win)) <= rule.HIGH_OFF
    print(f'| {name} | {n} | {fl / n:.2f} | {hi / n:.2f} | {mv / n:.2f} | {off / n:.0%} |')
