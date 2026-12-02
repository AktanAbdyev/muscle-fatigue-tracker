"""Прямая по частоте из живой записи (вид n каждую 3-ю секунду) - как её посчитает плата."""
import sys, re
pts = {1: [], 2: [], 3: []}
for ln in open(sys.argv[1], encoding='utf-8', errors='replace'):
    a = ln.rstrip('\n').split('\t', 2)
    if len(a) < 3 or a[1] != 'n' or 'max:150' not in a[2]:  # только строки вида "частота"
        continue
    t = float(a[0])
    for ch in (1, 2, 3):
        m = re.search(r'ch%d:(-?[\d.]+)' % ch, a[2])
        if m and float(m.group(1)) > 0:
            pts[ch].append((t, float(m.group(1))))
for ch, p in pts.items():
    # одна точка на секунду записи (вид держится ~1 с, частота за секунду одна)
    by = {}
    for t, f in p:
        by.setdefault(int(t), []).append(f)
    xs = sorted(by)
    ys = [sorted(by[x])[len(by[x]) // 2] for x in xs]
    n = len(xs)
    mx = sum(xs) / n; my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs); sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    k = sxy / sxx
    f0 = my + k * (xs[0] - mx); f1 = my + k * (xs[-1] - mx)
    print(f"ch{ch}: точек {n}, {xs[0]}-{xs[-1]} c, прямая {f0:.0f} > {f1:.0f} Гц, усталость {100 * (1 - f1 / f0):.1f}%")
