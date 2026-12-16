import json, math, collections, sys
R = 'd:/Robot Cortorl/hardware/F407_Carrier_2L/work/review/'
d = json.load(open(R+'pcb.json', encoding='utf8'))
cu = d['copper']
comps = d['components']
# ---------- 1 sch vs pcb
sch = {}
for f in ['sch_3fbf7a910a2428c3.json', 'sch_702a2bba3ea21740.json']:
    s = json.load(open(R+f, encoding='utf-8-sig'))['result']
    for c in s['components']:
        if c.get('componentType') != 'part': continue
        dg = c['designator']
        for p in c['pins']:
            sch.setdefault(dg, {}).setdefault(str(p['number']), set())
            if p['net']: sch[dg][str(p['number'])].add(p['net'])
out = []
P = out.append
P('== 1 SCH vs PCB')
pcbd = collections.defaultdict(list)
for c in comps: pcbd[c['designator']].append(c)
P('pcb comps %d, sch parts %d' % (len(comps), len(sch)))
P('only in pcb: %s' % sorted(set(pcbd)-set(sch)))
P('only in sch: %s' % sorted(set(sch)-set(pcbd)))
mism = 0
for dg, cl in pcbd.items():
    if dg not in sch: continue
    pn = collections.defaultdict(set)
    for c in cl:
        for p in c['pads']: pn[str(p['padNumber'])].add(p['net'] or '')
    for num in set(pn)|set(sch[dg]):
        a = pn.get(num, {'<nopad>'}); b = sch[dg].get(num, set()) or {''}
        if a != b:
            mism += 1; P('  MISMATCH %s.%s pcb=%s sch=%s' % (dg, num, a, b))
P('mismatch count %d' % mism)
# ---------- geometry
pads = []
for c in comps:
    for p in c['pads']:
        w, h = p['width'], p['height']
        if round(p.get('rotation', 0)) % 180 == 90: w, h = h, w
        lay = {1} if p['layer'] == 1 else ({2} if p['layer'] == 2 else {1, 2})
        pads.append(dict(id=c['designator']+'.'+str(p['padNumber']), net=p['net'] or '', x=p['x'], y=p['y'], hw=w/2, hh=h/2, layers=lay, tht=p['layer'] not in (1, 2), ell=(p['shape'][0] == 'ELLIPSE')))
segs = [dict(x1=l['startX'], y1=l['startY'], x2=l['endX'], y2=l['endY'], w=l['lineWidth'], layer=l['layer'], net=l['net'] or '') for l in cu['lines']]
vias = [dict(x=v['x'], y=v['y'], r=v['diameter']/2, net=v['net'] or '') for v in cu['vias']]

def sd(ax, ay, bx, by, cx, cy, dx, dy):
    def ps(px, py, x1, y1, x2, y2):
        vx, vy = x2-x1, y2-y1; L = vx*vx+vy*vy
        t = 0 if L == 0 else max(0, min(1, ((px-x1)*vx+(py-y1)*vy)/L))
        return math.hypot(px-x1-t*vx, py-y1-t*vy)
    def cr(o): return o
    # intersect?
    def orient(px, py, qx, qy, rx, ry): return (qx-px)*(ry-py)-(qy-py)*(rx-px)
    o1 = orient(ax, ay, bx, by, cx, cy); o2 = orient(ax, ay, bx, by, dx, dy)
    o3 = orient(cx, cy, dx, dy, ax, ay); o4 = orient(cx, cy, dx, dy, bx, by)
    if o1*o2 < 0 and o3*o4 < 0: return 0
    return min(ps(ax, ay, cx, cy, dx, dy), ps(bx, by, cx, cy, dx, dy), ps(cx, cy, ax, ay, bx, by), ps(dx, dy, ax, ay, bx, by))

def seg_rect(s, p):
    x0, x1, y0, y1 = p['x']-p['hw'], p['x']+p['hw'], p['y']-p['hh'], p['y']+p['hh']
    for (px, py) in ((s['x1'], s['y1']), (s['x2'], s['y2'])):
        if x0 <= px <= x1 and y0 <= py <= y1: return 0
    e = [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return min(sd(s['x1'], s['y1'], s['x2'], s['y2'], *q) for q in e)

def pt_rect(px, py, p, r=0):
    dx = max(abs(px-p['x'])-p['hw'], 0); dy = max(abs(py-p['y'])-p['hh'], 0)
    return math.hypot(dx, dy)-r

def segbb(s, m=0):
    return (min(s['x1'], s['x2'])-m, min(s['y1'], s['y2'])-m, max(s['x1'], s['x2'])+m, max(s['y1'], s['y2'])+m)

# nodes
N = []  # items: ('s',i) ('v',i) ('p',i) ('f',key)
idx = {}
def node(k):
    if k not in idx: idx[k] = len(idx); par.append(len(par))
    return idx[k]
par = []
def find(a):
    while par[a] != a: par[a] = par[par[a]]; a = par[a]
    return a
def uni(a, b):
    a, b = find(a), find(b)
    if a != b: par[a] = b
def build(use_pour):
    global idx, par
    idx = {}; par = []
    for i in range(len(segs)): node(('s', i))
    for i in range(len(vias)): node(('v', i))
    for i in range(len(pads)): node(('p', i))
    # grid
    G = 100
    def cells(bb):
        for gx in range(int(bb[0]//G), int(bb[2]//G)+1):
            for gy in range(int(bb[1]//G), int(bb[3]//G)+1): yield (gx, gy)
    grid = collections.defaultdict(lambda: collections.defaultdict(list))
    for i, s in enumerate(segs):
        for c in cells(segbb(s, s['w']/2+1)): grid[('s', s['layer'])][c].append(i)
    contacts = []  # (kind, a, b, gap, pair?)
    # seg-seg
    seen = set()
    for key in (('s', 1), ('s', 2)):
        for c, lst in grid[key].items():
            for a in range(len(lst)):
                for b in range(a+1, len(lst)):
                    i, j = lst[a], lst[b]
                    if (i, j) in seen: continue
                    seen.add((i, j))
                    A, B = segs[i], segs[j]
                    gap = sd(A['x1'], A['y1'], A['x2'], A['y2'], B['x1'], B['y1'], B['x2'], B['y2'])-A['w']/2-B['w']/2
                    contacts.append((('s', i), ('s', j), gap, A['layer']))
    # seg-pad, via-pad, via-seg
    for pi, p in enumerate(pads):
        for L in p['layers']:
            bbp = (p['x']-p['hw'], p['y']-p['hh'], p['x']+p['hw'], p['y']+p['hh'])
            cand = set()
            for c in cells((bbp[0]-5, bbp[1]-5, bbp[2]+5, bbp[3]+5)): cand.update(grid[('s', L)].get(c, []))
            for i in cand:
                s = segs[i]
                contacts.append((('s', i), ('p', pi), seg_rect(s, p)-s['w']/2, L))
        for vi, v in enumerate(vias):
            if abs(v['x']-p['x']) < p['hw']+30 and abs(v['y']-p['y']) < p['hh']+30:
                contacts.append((('v', vi), ('p', pi), pt_rect(v['x'], v['y'], p)-v['r'], 0))
    for vi, v in enumerate(vias):
        for L in (1, 2):
            cand = set()
            for c in cells((v['x']-v['r']-5, v['y']-v['r']-5, v['x']+v['r']+5, v['y']+v['r']+5)): cand.update(grid[('s', L)].get(c, []))
            for i in cand:
                s = segs[i]
                dd = sd(v['x'], v['y'], v['x'], v['y'], s['x1'], s['y1'], s['x2'], s['y2'])-v['r']-s['w']/2
                contacts.append((('v', vi), ('s', i), dd, L))
        for vj in range(vi+1, len(vias)):
            w = vias[vj]
            if abs(v['x']-w['x']) < 40 and abs(v['y']-w['y']) < 40:
                contacts.append((('v', vi), ('v', vj), math.hypot(v['x']-w['x'], v['y']-w['y'])-v['r']-w['r'], 0))
    for pi, p in enumerate(pads):
        for pj in range(pi+1, len(pads)):
            q = pads[pj]
            if p['layers'] & q['layers'] and abs(p['x']-q['x']) < p['hw']+q['hw']+10 and abs(p['y']-q['y']) < p['hh']+q['hh']+10:
                gx = abs(p['x']-q['x'])-p['hw']-q['hw']; gy = abs(p['y']-q['y'])-p['hh']-q['hh']
                gap = max(gx, gy) if (gx < 0 or gy < 0) else math.hypot(gx, gy)
                contacts.append((('p', pi), ('p', pj), gap, 0))
    return contacts
contacts = build(False)
nm = lambda k: (segs[k[1]]['net'] if k[0] == 's' else vias[k[1]]['net'] if k[0] == 'v' else pads[k[1]]['net'])
def desc(k):
    if k[0] == 's':
        s = segs[k[1]]; return 'seg L%d (%.0f,%.0f)-(%.0f,%.0f) w%.1f [%s]' % (s['layer'], s['x1'], s['y1'], s['x2'], s['y2'], s['w'], s['net'])
    if k[0] == 'v': v = vias[k[1]]; return 'via (%.0f,%.0f) [%s]' % (v['x'], v['y'], v['net'])
    p = pads[k[1]]; return 'pad %s (%.0f,%.0f) [%s]' % (p['id'], p['x'], p['y'], p['net'])
P('\n== 2b SHORTS / near (gap<4mil between different nets)')
shorts = []
for a, b, gap, L in contacts:
    if gap < 6 and nm(a) != nm(b):
        # ignore pad-pad same-component?
        shorts.append((gap, a, b, L))
shorts.sort(key=lambda t: t[0])
# ignore pad-pad within same component with different nets (footprint intrinsic) but list count
pp = [s for s in shorts if s[1][0] == 'p' and s[2][0] == 'p']
oth = [s for s in shorts if not (s[1][0] == 'p' and s[2][0] == 'p')]
P('pad-pad near pairs (footprint intrinsic, diff nets) %d (gap<6): min gaps:' % len(pp))
for g, a, b, L in pp[:15]: P('   %.1f %s | %s' % (g, desc(a), desc(b)))
P('copper-involved near/short count %d' % len(oth))
for g, a, b, L in oth[:80]: P('  gap %.1f L%s %s  <->  %s' % (g, L, desc(a), desc(b)))
# union by contact gap<=0 (and same net or not -> to detect shorts)
build(False)
# rebuild nodes
idx = {}; par = []
for i in range(len(segs)): node(('s', i))
for i in range(len(vias)): node(('v', i))
for i in range(len(pads)): node(('p', i))
for a, b, gap, L in contacts:
    if gap <= 0.5: uni(node(a), node(b))
# vias join top/bottom segments via via node already. pours
def parse_fill(src):
    contours = src if isinstance(src[0], list) else [src]
    res = []
    for ct in contours:
        pts = []; mode = None; i = 0
        pts.append((ct[0], ct[1])); i = 2
        while i < len(ct):
            t = ct[i]
            if t == 'L': mode = 'L'; i += 1
            elif t == 'ARC': mode = 'A'; i += 1
            elif mode == 'L': pts.append((ct[i], ct[i+1])); i += 2
            else:
                if i+2 < len(ct)+0 and not isinstance(ct[i+2], str): pts.append((ct[i+1], ct[i+2])); i += 3
                else: i += 3
        res.append(pts)
    return res
def pip(x, y, poly):
    c = False; n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]; x2, y2 = poly[(i+1) % n]
        if (y1 > y) != (y2 > y) and x < (x2-x1)*(y-y1)/(y2-y1)+x1: c = not c
    return c
fills = []
for pr in cu['poured']:
    for f in pr['fills']:
        cts = parse_fill(f['source'])
        xs = [p[0] for c in cts for p in c]; ys = [p[1] for c in cts for p in c]
        fills.append(dict(net=pr['net'], layer=pr['layer'], id=f['id'], cts=cts, bb=(min(xs), min(ys), max(xs), max(ys)), node=node(('f', f['id']))))
        par[:]  # noqa
# node() appended to par w/o resizing issue: ok
def infill(x, y, f):
    b = f['bb']
    if not (b[0]-1 <= x <= b[2]+1 and b[1]-1 <= y <= b[3]+1): return False
    # even-odd across contours
    cnt = 0
    for c in f['cts']:
        if pip(x, y, c): cnt += 1
    return cnt % 2 == 1
for f in fills:
    for pi, p in enumerate(pads):
        if p['net'] == f['net'] and f['layer'] in p['layers'] and infill(p['x'], p['y'], f): uni(f['node'], node(('p', pi)))
    for vi, v in enumerate(vias):
        if v['net'] == f['net'] and infill(v['x'], v['y'], f): uni(f['node'], node(('v', vi)))
    for si, s in enumerate(segs):
        if s['net'] == f['net'] and s['layer'] == f['layer'] and (infill(s['x1'], s['y1'], f) or infill(s['x2'], s['y2'], f)): uni(f['node'], node(('s', si)))
clus = collections.defaultdict(list)
allk = [('s', i) for i in range(len(segs))]+[('v', i) for i in range(len(vias))]+[('p', i) for i in range(len(pads))]
for k in allk: clus[find(node(k))].append(k)
for f in fills: clus[find(f['node'])].append(('f', f['id']))
P('\n== 2a CONNECTIVITY (incl. pours)')
cl_by_net = collections.defaultdict(list)
for r, lst in clus.items():
    nets = collections.Counter(nm(k) for k in lst if k[0] != 'f')
    fn = [f for f in fills if find(f['node']) == r]
    for f in fn: nets[f['net']] += 0
    real = {n for n in nets if n}
    if len(real) > 1: P('  SHORT cluster nets %s: e.g. %s' % (sorted(real), [desc(k) for k in lst if k[0] != 'f' and nm(k) in real][:4]))
    for n in real: cl_by_net[n].append(lst)
open_nets = 0
for n, cl in sorted(cl_by_net.items()):
    padcl = [[pads[k[1]]['id'] for k in l if k[0] == 'p' and pads[k[1]]['net'] == n] for l in cl]
    padcl = [x for x in padcl if x]
    if len(padcl) > 1:
        open_nets += 1
        P('  OPEN net %s: %d pad-groups: %s' % (n, len(padcl), padcl))
P('nets with pads: %d, open nets: %d' % (len(cl_by_net), open_nets))
pad_nets = set(p['net'] for p in pads if p['net'])
P('pad nets total %d; nets w/o any copper cluster: %s' % (len(pad_nets), sorted(pad_nets-set(cl_by_net))))
# pads with net but alone (single pad cluster for net with >1 pad) covered above. Pads with no net touched by copper
for r, lst in clus.items():
    nets = {nm(k) for k in lst if k[0] != 'f'}
    # unlabeled pad connected to nothing else
isl = []
for f in fills:
    members = [k for k in clus[find(f['node'])] if k[0] == 'p']
    if not members and f['net'] == 'GND': isl.append(f)
P('GND fill pieces with no pad connection (islands/or piece-of-pour via other fills): %d of %d' % (len(isl), sum(1 for f in fills if f['net'] == 'GND')))
for f in isl[:20]: P('   island L%d bb=%s' % (f['layer'], [round(v) for v in f['bb']]))
json.dump(dict(), open(R+'_dummy.json', 'w'))
# ---------- 3 widths
P('\n== 3 NET WIDTH SUMMARY (min width, total len, via count)')
for n in ['VM_24V', 'VM_RAW', 'GND', '+5V', '+3V3']:
    ss = [s for s in segs if s['net'] == n]
    if ss:
        ww = collections.Counter(round(s['w'], 1) for s in ss)
        P('  %s segs=%d vias=%d widths=%s' % (n, len(ss), sum(1 for v in vias if v['net'] == n), dict(sorted(ww.items()))))
        narrow = sorted(ss, key=lambda s: s['w'])[:5]
        for s in narrow: P('     narrow L%d (%.0f,%.0f)-(%.0f,%.0f) w=%.1f' % (s['layer'], s['x1'], s['y1'], s['x2'], s['y2'], s['w']))
vv = collections.Counter(v['net'] for v in vias)
P('via nets: %s' % dict(vv.most_common(12)))
# ---------- 7 edge
ol = d['outline']['points']
oseg = [(ol[i][0], ol[i][1], ol[(i+1) % len(ol)][0], ol[(i+1) % len(ol)][1]) for i in range(len(ol))]
P('\n== 7 EDGE distance <12mil')
cnt = 0
for s in segs:
    dm = min(sd(s['x1'], s['y1'], s['x2'], s['y2'], *o) for o in oseg)-s['w']/2
    if dm < 12: cnt += 1; P('  seg L%d (%.0f,%.0f)-(%.0f,%.0f) [%s] edge=%.1f' % (s['layer'], s['x1'], s['y1'], s['x2'], s['y2'], s['net'], dm))
for v in vias:
    dm = min(sd(v['x'], v['y'], v['x'], v['y'], *o) for o in oseg)-v['r']
    if dm < 12: cnt += 1; P('  via (%.0f,%.0f) [%s] edge=%.1f' % (v['x'], v['y'], v['net'], dm))
for p in pads:
    dm = min(min(sd(p['x']-p['hw'], p['y']-p['hh'], p['x']+p['hw'], p['y']-p['hh'], *o), sd(p['x']-p['hw'], p['y']+p['hh'], p['x']+p['hw'], p['y']+p['hh'], *o), sd(p['x']-p['hw'], p['y']-p['hh'], p['x']-p['hw'], p['y']+p['hh'], *o), sd(p['x']+p['hw'], p['y']-p['hh'], p['x']+p['hw'], p['y']+p['hh'], *o)) for o in oseg)
    if dm < 12: cnt += 1; P('  pad %s (%.0f,%.0f) edge=%.1f' % (p['id'], p['x'], p['y'], dm))
P('edge objects %d' % cnt)
open(R+'audit_out.txt', 'w', encoding='utf8').write('\n'.join(out))
print('done', len(out))
