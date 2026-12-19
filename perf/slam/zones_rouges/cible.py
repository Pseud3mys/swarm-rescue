"""python cible.py PARTIE.bb.jsonl T CIBLE : trajectoire vraie, mission, radio de la cible sur les 80 pas avant T."""
import json, sys, math
p, T, C = sys.argv[1], int(sys.argv[2]), sys.argv[3]
rows = []
for l in open(p):
    s = json.loads(l)
    if 't' not in s: continue
    if T - 80 <= s['t'] <= T:
        d = next(d for d in s['dr'] if d[0] == int(C)); a = s['ag'].get(C, {})
        rows.append((s['t'], d[1], d[2], a.get('k'), a.get('task'), a.get('radio'), a.get('h'), a.get('cmd'), a.get('ev'), a.get('tr')))
    if s['t'] > T: break
x0, y0 = rows[-1][1], rows[-1][2]
for r in rows[::8]:
    print(r[0], round(r[1]), round(r[2]), 'dist_fin', round(math.hypot(r[1]-x0, r[2]-y0), 1), r[3], r[4], 'radio', r[5], 'cmd', r[7], r[8] or '')
