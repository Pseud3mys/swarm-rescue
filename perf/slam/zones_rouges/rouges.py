"""python rouges.py PARTIE.bb.jsonl[.gz] ... : morts, rouges (par raison) vrais / faux, oranges sur vivants."""
import gzip, json, math, sys, collections, re

def rd(p):
    f = gzip.open(p, 'rt') if p.endswith('.gz') else open(p)
    head = None; S = []
    for l in f:
        try: s = json.loads(l)
        except Exception: break
        if s.get('type') == 'tete': head = s; continue
        if 't' in s: S.append(s)
    return head, S

def inbox(b, x, y): return b[0] <= x <= b[2] and b[1] <= y <= b[3]

def main(p):
    head, S = rd(p)
    Z = collections.defaultdict(list)
    for k, b in head.get('zones_vraies', []): Z[k].append(b)
    death = {}
    reds = []        # (t, obs, why, x, y, tgt, dead, nocom)
    or_alive = set(); or_dead = set()
    for s in S:
        t = s['t']; tr = {d[0]: d for d in s['dr']}
        for d in s['dr']:
            if d[4] and d[0] not in death: death[d[0]] = t
        for o, a in s['ag'].items():
            o = int(o)
            for z in a.get('zl', []):
                what = z[1] if isinstance(z, list) else str(z)
                m = re.match(r'rouge \((.*)\)', str(what))
                if m:
                    x, y = z[2][0], z[2][1]
                    b = min(((math.hypot(d[1]-x, d[2]-y), k) for k, d in tr.items() if k != o), default=(1e9, None))
                    tgt = b[1] if b[0] < 40 else None
                    reds.append((t, o, m.group(1), round(x), round(y), tgt, tgt is not None and tr[tgt][4], round(b[0]),
                                 any(inbox(bb, x, y) for bb in Z['NoComZone']), a.get('radio')))
            for w in a.get('zw', []):
                if not w[3] or w[4]: continue
                x, y = w[0], w[1]
                b = min(((math.hypot(d[1]-x, d[2]-y), k) for k, d in tr.items() if k != o), default=(1e9, None))
                if b[0] < 40:
                    (or_dead if tr[b[1]][4] else or_alive).add((o, w[8]))
    last = S[-1]
    name = p.split('/')[-1].split('.')[0]
    fr = [r for r in reds if not r[6]]
    c = collections.Counter(r[2] for r in reds); cf = collections.Counter(r[2] for r in fr)
    print(f"{name}: pas {last['t']} morts {len(death)} {sorted(death.items(), key=lambda kv: kv[1])}")
    print(f"   rouges {len(reds)} {dict(c)} ; FAUX {len(fr)} {dict(cf)} ; oranges sur vivants {len(or_alive)}, sur épaves {len(or_dead)}")
    for r in fr:
        print("   FAUX rouge t=%d obs=D%d %s (%d,%d) cible=%s d=%s nocom=%s radio_obs=%s" % (r[0], r[1], r[2], r[3], r[4], r[5], r[7], r[8], r[9]))
    for k, tk in sorted(death.items(), key=lambda kv: kv[1]):
        pass
    return len(death), len(fr), len(reds)

if __name__ == '__main__':
    for p in sys.argv[1:]: main(p)
