"""
把 AMB82（fall_guard）紀錄中的一段畫成 SVG 時間圖：地面點、高處點（每幀平均）、移動點（1 秒內）與狀態色帶。
資料直接取自 AMB82 每幀輸出的 S 行，用於報告。

    python analysis/plot_timeline_svg.py <紀錄檔> <開始秒> <結束秒> > out.svg
"""
import sys

STATE_FILL = {0: '#d9d9d9', 1: '#9fd49f', 2: '#f5c76b', 3: '#e06666'}
STATE_NAME = {0: '無人', 1: '活動中', 2: '疑似跌倒', 3: '跌倒警報'}


def main():
    path, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    rows = []
    for line in open(path, encoding='utf-8', errors='ignore'):
        a = line.strip().split(',')
        if len(a) >= 8 and a[1] == 'S':
            t = int(a[0]) / 1000
            if t0 <= t <= t1:
                rows.append((t - t0, int(a[3]), int(a[5]) / 100, int(a[6]) / 100, int(a[7])))
    W, H = 700, 250
    L, R, T, B = 46, 46, 14, 58
    pw, ph = W - L - R, H - T - B
    span = t1 - t0
    X = lambda t: L + t / span * pw                     # noqa: E731
    Y = lambda v: T + ph - min(v, 3.0) / 3.0 * ph       # noqa: E731  左軸 0–3 點/幀
    YM = lambda v: T + ph - min(v, 40) / 40 * ph        # noqa: E731  右軸 0–40 點/秒
    o = [f'<svg viewBox="0 0 {W} {H}" width="100%" style="max-height:62mm" xmlns="http://www.w3.org/2000/svg">',
         '<g font-size="11" fill="#111">']
    for k in range(4):                                   # 格線與左軸
        y = Y(k)
        o.append(f'<line x1="{L}" y1="{y:.1f}" x2="{L + pw}" y2="{y:.1f}" stroke="#ddd"/>')
        o.append(f'<text x="{L - 6}" y="{y + 4:.1f}" text-anchor="end">{k}</text>')
    for k in (0, 20, 40):                                # 右軸
        o.append(f'<text x="{L + pw + 6}" y="{YM(k) + 4:.1f}">{k}</text>')
    o.append(f'<text x="12" y="{T + ph / 2:.0f}" transform="rotate(-90 12 {T + ph / 2:.0f})" text-anchor="middle">點數／幀</text>')
    o.append(f'<text x="{W - 10}" y="{T + ph / 2:.0f}" transform="rotate(90 {W - 10} {T + ph / 2:.0f})" text-anchor="middle">移動點／秒</text>')
    for t, _, _, _, mv in rows:                          # 移動點柱
        if mv:
            o.append(f'<line x1="{X(t):.1f}" y1="{YM(0):.1f}" x2="{X(t):.1f}" y2="{YM(mv):.1f}" stroke="#f3b0b0" stroke-width="2.4"/>')
    for idx, col, dash in ((3, '#2e7d32', '5 3'), (2, '#1f4e9c', '')):   # 高處、地面
        pts = ' '.join(f'{X(r[0]):.1f},{Y(r[idx]):.1f}' for r in rows)
        o.append(f'<polyline points="{pts}" fill="none" stroke="{col}" stroke-width="2"'
                 + (f' stroke-dasharray="{dash}"' if dash else '') + '/>')
    yb = T + ph + 8                                      # 狀態色帶
    for i, r in enumerate(rows):
        x0 = X(r[0])
        x1 = X(rows[i + 1][0]) if i + 1 < len(rows) else X(span)
        o.append(f'<rect x="{x0:.1f}" y="{yb}" width="{max(0.6, x1 - x0):.1f}" height="10" fill="{STATE_FILL[r[1]]}"/>')
    prev = None                                          # 狀態轉換標記
    for t, s, *_ in rows:
        if s != prev and prev is not None:
            o.append(f'<line x1="{X(t):.1f}" y1="{T}" x2="{X(t):.1f}" y2="{yb + 10}" stroke="#555" stroke-dasharray="2 3"/>')
            o.append(f'<text x="{X(t) + 3:.1f}" y="{T + 10}" font-size="10">{STATE_NAME[s]}</text>')
        prev = s
    for k in range(0, int(span) + 1, 5):                 # 時間軸
        o.append(f'<text x="{X(k):.1f}" y="{yb + 24}" text-anchor="middle">{k}</text>')
    o.append(f'<text x="{L + pw / 2:.0f}" y="{yb + 38}" text-anchor="middle">時間（秒）</text>')
    lx = L                                               # 圖例
    for col, name, dash in (('#1f4e9c', '地面點', ''), ('#2e7d32', '高處點', '5 3')):
        o.append(f'<line x1="{lx}" y1="{H - 4}" x2="{lx + 22}" y2="{H - 4}" stroke="{col}" stroke-width="2"'
                 + (f' stroke-dasharray="{dash}"' if dash else '') + '/>')
        o.append(f'<text x="{lx + 26}" y="{H}">{name}</text>')
        lx += 86
    o.append(f'<rect x="{lx}" y="{H - 10}" width="8" height="10" fill="#f3b0b0"/><text x="{lx + 12}" y="{H}">移動點</text>')
    lx += 70
    for s in (1, 2, 3):
        o.append(f'<rect x="{lx}" y="{H - 10}" width="14" height="10" fill="{STATE_FILL[s]}"/><text x="{lx + 18}" y="{H}">{STATE_NAME[s]}</text>')
        lx += 80
    o.append('</g></svg>')
    print('\n'.join(o))


if __name__ == '__main__':
    main()
