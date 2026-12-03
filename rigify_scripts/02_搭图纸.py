# 第 2 步 · 搭 metarig(图纸). 由 00_运行.py 在后台 Blender 里打开「模板metarig.blend」运行, 不碰用户的工程
#   骨骼位置: 直接取 MMD 变形骨的位置(这样权重只改名不用重刷)
#   骨骼集合 / UI 行 / 颜色 / Rigify 参数: 抄模板 metarig
#   链条按配置里的「链条」表搭; 有带权重的骨没进表, 就写一份草稿 链条草稿.txt 并停下
#   搭好后在后台试生成一次, 通过才算完成
# 输出: 工作文件夹/metarig.blend(只含新 metarig) + vgmap.json(顶点组改名表) + 链条信息.json
import bpy, json, sys, os, re, math
from mathutils import Vector

if 'CFG' not in globals():
    CFG = json.load(open(sys.argv[sys.argv.index('--') + 1], encoding='utf-8'))
_log = open(os.path.join(CFG['工作文件夹'], '_后台输出.txt'), 'w', encoding='utf-8')
def print(*a, _p=print, **k):          # 同时写进文件, 运行器从文件读(后台 Blender 的控制台输出混着插件的信息)
    _p(*a, **k); _log.write(' '.join(str(x) for x in a) + '\n'); _log.flush()
OUT = CFG['工作文件夹']
NEW_NAME = CFG['metarig']
# 模板里拿来抄参数的骨(模板metarig.blend 里的骨名)
TEMPLATE = '模板_metarig'
T_HAIR0, T_HAIR1 = '样本_头发', '样本_头发.001'      # 头发: 逐骨 FK
T_ACC0,  T_ACC1  = '样本_饰品', '样本_饰品.001'      # 饰品: 逐骨 FK
T_SK0,   T_SK1   = '样本_裙摆', '样本_裙摆.001'      # 裙摆: spline_tentacle
COLS = {'头发': '头发 (FK)', '饰品': '饰品 (FK)', '裙摆': '裙摆 (IK)'}

B = {b['n']: b for b in json.load(open(os.path.join(OUT, "mmd_bones.json"), encoding='utf-8'))}
H = json.load(open(os.path.join(OUT, "heel.json")))
def h(n): return Vector(B[n]['h'])
def t(n): return Vector(B[n]['t'])

src = bpy.data.objects[TEMPLATE]
data = src.data.copy(); data.name = NEW_NAME
obj = bpy.data.objects.new(NEW_NAME, data); bpy.context.scene.collection.objects.link(obj)
# 必须清掉这几个指针, 否则写出时会把模板的 rig、控制器形状、rig_ui 文本一起带走
for k in ('rigify_target_rig', 'rigify_finalize_script', 'rigify_widgets_collection', 'rigify_rig_ui'):
    try: setattr(data, k, None)
    except Exception as e: print('清指针失败', k, e)
# 模板开着 X 轴镜像编辑时, 写 .L 骨的位置会把同名 .R 骨也镜像过去, 模型稍不对称或者左右编号没对上就错位
MIRROR = data.use_mirror_x; data.use_mirror_x = False

S = []; VG = {}; LIMB = {}; MAP = {}       # MAP: MMD 骨名 -> metarig 骨名(给链条找父级用)
F = (0, -1, 0); UP = (0, 0, 1); BK = (0, 1, 0)
def add(name, hd, tl, par, tmpl, cols, roll, conn=False, vg=None, head_region=False):
    assert name not in {s['n'] for s in S}, ('骨名重复了, 链条表里两行用了同一个名字?', name)
    S.append(dict(n=name, h=Vector(hd), t=Vector(tl), p=par, tmpl=tmpl, cols=cols, roll=roll, conn=conn, hr=head_region))
    for g in ([] if not vg else vg if isinstance(vg, list) else [vg]):
        VG[g] = 'DEF-' + name; MAP[g] = name

# ---------- 身体(MMD 标准骨名) ----------
# 脊椎 basic_spine(pivot_pos=1) + super_head 2 节(脖子+头)
# 躯干节数跟模型走: 上半身/上半身2, 有带权重的 上半身3 就多一节
# 脖子的头必须 = 胸(最上一节躯干)的尾, 且不能 use_connect(连上会被 basic_spine 吞掉 -> CONFLICT)
TORSO = ['上半身', '上半身2'] + (['上半身3'] if '上半身3' in B and B['上半身3']['w'] > 0 else [])
add('spine', t('下半身'), h('上半身'), None, 'spine', ['Torso'], F, vg='下半身')
for i, bn in enumerate(TORSO):
    add('spine.%03d' % (i+1), h(bn), t(bn), 'spine' if i == 0 else 'spine.%03d' % i, 'spine.001', ['Torso'], F, True, bn)
CHEST = 'spine.%03d' % len(TORSO)
NECK  = 'spine.%03d' % (len(TORSO) + 1)
HEAD  = 'spine.%03d' % (len(TORSO) + 2)
add(NECK, t(TORSO[-1]), t('首'), CHEST, 'spine.004', ['Torso'], F, False, '首')
add(HEAD, h('頭'), t('頭'), NECK, 'spine.005', ['Torso'], F, True, '頭')
for s in 'LR':
    add('shoulder.'+s, h('肩.'+s), t('肩.'+s), CHEST, 'shoulder.'+s, ['Torso'], UP, vg='肩.'+s)
    add('upper_arm.'+s, h('腕.'+s), h('ひじ.'+s), 'shoulder.'+s, 'upper_arm.'+s, ['Arm.%s (IK)' % s], F)
    add('forearm.'+s, h('ひじ.'+s), h('手首.'+s), 'upper_arm.'+s, 'forearm.'+s, ['Arm.%s (IK)' % s], F, True)
    add('hand.'+s, h('手首.'+s), t('手首.'+s), 'forearm.'+s, 'hand.'+s, ['Arm.%s (IK)' % s], F, True, '手首.'+s)
    # 大小臂: 主骨 + 捩骨 合并后按位置分给 Rigify 两段(第 5 步处理)
    LIMB['upper_arm.'+s] = ['腕.'+s, '腕捩.'+s, '腕捩1.'+s, '腕捩2.'+s, '腕捩3.'+s]
    LIMB['forearm.'+s] = ['ひじ.'+s, '手捩.'+s, '手捩1.'+s, '手捩2.'+s, '手捩3.'+s]
    # 掌心法线: 中指方向 × (食指根 - 小指根), 取朝下的那个; 手指骨 Z 轴指向掌心
    d = (h('中指先.'+s) - h('中指１.'+s)).normalized(); acr = h('人指１.'+s) - h('小指１.'+s)
    n = d.cross(acr).normalized()
    if n.z > 0: n = -n
    wr = h('手首.'+s)
    for i, (fn, rf) in enumerate([('人指', 'f_index'), ('中指', 'f_middle'), ('薬指', 'f_ring'), ('小指', 'f_pinky')]):
        base = h(fn+'１.'+s)
        add('palm.0%d.%s' % (i+1, s), wr.lerp(base, 0.5), base, 'hand.'+s, 'palm.0%d.%s' % (i+1, s), ['Fingers'], tuple(n))
        segs = [fn+'１.'+s, fn+'２.'+s, fn+'３.'+s, fn+'先.'+s]
        for k in range(3):
            nm = '%s.0%d.%s' % (rf, k+1, s)
            par = ('palm.0%d.%s' % (i+1, s)) if k == 0 else '%s.0%d.%s' % (rf, k, s)
            add(nm, h(segs[k]), h(segs[k+1]), par, nm, ['Fingers'], tuple(n), k > 0, segs[k])
    segs = ['親指０.'+s, '親指１.'+s, '親指２.'+s, '親指先.'+s]
    for k in range(3):
        nm = 'thumb.0%d.%s' % (k+1, s)
        # 拇指往掌心斜着扣: Z = 掌法线 + 指向中指根, 各自去掉沿拇指方向的分量
        dd = (h(segs[k+1]) - h(segs[k])).normalized(); tm = (h('中指１.'+s) - h(segs[k])).normalized()
        tn = ((n - dd * n.dot(dd)).normalized() + (tm - dd * tm.dot(dd)).normalized()).normalized()
        add(nm, h(segs[k]), h(segs[k+1]), 'palm.01.'+s if k == 0 else 'thumb.0%d.%s' % (k, s), nm, ['Fingers'], tuple(tn), k > 0, segs[k])
    # 腿: MMD 真正带权重的是 D 骨(足D/ひざD/足首D), 不带 D 的只给 IK 用
    # 膝盖转轴(配置 膝盖轴):
    #   "Rigify"(默认) = Z 朝正后, 下蹲时膝盖朝正前方;
    #   "MMD" = 对齐 MMD ひざ 的 X 轴(MMD 足IK 弯膝盖永远绕它转). 多数模型这根轴斜 4~5°, 下蹲时膝盖会往里收 1~2cm,
    #           换来的是 5B 导出 VMD「足IK 开」时膝盖和 Blender 里完全一致. 旧的 mmd_bones.json 没有 x 就按默认
    kr = {}
    for nm, a, b in (('thigh', '足D.'+s, 'ひざD.'+s), ('shin', 'ひざD.'+s, '足首D.'+s)):
        dd = (h(b) - h(a)).normalized(); x0 = dd.cross(Vector(BK)).normalized()
        kx = Vector(B['ひざ.'+s]['x']) if CFG.get('膝盖轴', 'Rigify') == 'MMD' and 'x' in B.get('ひざ.'+s, {}) else x0
        kx = (kx - dd * kx.dot(dd)).normalized()
        if kx.dot(x0) < 0: kx = -kx                 # 保持原来的正方向, 不然 IK 会往反方向弯
        kr[nm] = tuple(kx.cross(dd))                # align_roll 要的是 Z 轴
    add('thigh.'+s, h('足D.'+s), h('ひざD.'+s), 'spine', 'thigh.'+s, ['Leg.%s (IK)' % s], kr['thigh'])
    add('shin.'+s, h('ひざD.'+s), h('足首D.'+s), 'thigh.'+s, 'shin.'+s, ['Leg.%s (IK)' % s], kr['shin'], True)
    add('foot.'+s, h('足首D.'+s), h('足先EX.'+s), 'shin.'+s, 'foot.'+s, ['Leg.%s (IK)' % s], BK, True, '足首D.'+s)
    add('toe.'+s, h('足先EX.'+s), t('足先EX.'+s), 'foot.'+s, 'toe.'+s, ['Leg.%s (IK)' % s], UP, True, '足先EX.'+s)
    x = h('足首D.'+s).x
    add('heel.02.'+s, (x-0.03, H[s]['ymax']-0.03, 0.0), (x+0.03, H[s]['ymax']-0.03, 0.0), 'foot.'+s, 'heel.02.'+s, ['Leg.%s (IK)' % s], UP)
    LIMB['thigh.'+s] = ['足D.'+s]; LIMB['shin.'+s] = ['ひざD.'+s]
    # 眼睛: 普通 super_copy(没有眼皮骨不能用 skin_eye)
    if '目.'+s in B:
        # 眼骨朝正前(MMD 的 目 多半往外斜 30° 以上; 斜着的话目标点左右分得很开, 挪总控时两眼转得不一样)
        add('eye.'+s, h('目.'+s), h('目.'+s) + Vector((0, -max((t('目.'+s) - h('目.'+s)).length, 0.02), 0)), HEAD, T_ACC0, ['eye'], UP, vg='目.'+s)
HAS_EYE = 'eye.L' in {x['n'] for x in S} and 'eye.R' in {x['n'] for x in S}
for k, lst in LIMB.items():
    for g in lst: MAP[g] = k
# 没权重的 MMD 控制骨, 只用来给链条找父级
for s in 'LR':
    MAP.update({'足.'+s: 'thigh.'+s, 'ひざ.'+s: 'shin.'+s, '足首.'+s: 'foot.'+s, '肩P.'+s: 'shoulder.'+s, '肩C.'+s: 'shoulder.'+s,
                '腰キャンセル.'+s: 'spine', '親指先.'+s: 'thumb.03.'+s})
MAP.update({'首': NECK, '頭': HEAD, '両目': HEAD, '上半身': 'spine.001'})
for n in ('センター', 'グルーブ', '腰', '全ての親'):   # 少数模型在这几根上刷了权重, 归到腰
    MAP[n] = 'spine'
    if n in B and B[n]['w'] > 0: VG[n] = 'DEF-spine'

# ---------- 链条(按配置的「链条」表) ----------
KIDS = {}
for _b in B.values():
    if _b['p']: KIDS.setdefault(_b['p'], []).append(_b['n'])
WORD = {'头': HEAD, '脖子': NECK, '胸': CHEST, '腰': 'spine', '腹': 'spine.001'}
for s, w in (('L', '左'), ('R', '右')):
    WORD.update({w+'肩': 'shoulder.'+s, w+'大臂': 'upper_arm.'+s, w+'小臂': 'forearm.'+s, w+'手': 'hand.'+s,
                 w+'大腿': 'thigh.'+s, w+'小腿': 'shin.'+s, w+'脚': 'foot.'+s})
NAMEW = {v: k for k, v in WORD.items()}
def depth(n):
    k = 0
    while B[n]['p']: n = B[n]['p']; k += 1
    return k
def nat(n): return [int(x) if x.isdigit() else x for x in re.split(r'(\d+)', n)]
def side(x): return '.L' if x > 0.005 else ('.R' if x < -0.005 else '')

def roots_of(spec, k):
    if isinstance(spec, (list, tuple)):
        bad = [x for x in spec if x not in B]
        assert not bad, ('链条表第 %d 行: 骨架里没有这些骨' % k, bad[:5])
        return list(spec)
    if '*' not in spec:
        assert spec in B, ('链条表第 %d 行: 骨架里没有「%s」(名字要和大纲里的骨名一模一样)' % (k, spec))
        return [spec]
    rx = re.compile('^' + re.escape(spec).replace(r'\*', r'\d*') + '$')
    ms = [n for n in B if rx.match(n)]
    rs = sorted([n for n in ms if not (B[n]['p'] and rx.match(B[n]['p']))], key=nat)
    assert rs, ('链条表第 %d 行: 「%s」一根骨都没匹配到' % (k, spec))
    return rs

ENT = []
for k, e in enumerate(CFG['链条'], 1):
    assert len(e) >= 3 and e[2] in COLS, ('链条表第 %d 行格式不对, 应该是 ("名字", "首节骨", "头发/饰品/裙摆")' % k, e)
    opt = e[3] if len(e) > 3 and isinstance(e[3], dict) else {}
    ENT.append(dict(name=e[0], roots=roots_of(e[1], k), kind=e[2], opt=opt, k=k))
ALLROOTS = {r for en in ENT for r in en['roots']}
dup = [r for r in ALLROOTS if sum(r in en['roots'] for en in ENT) > 1]
assert not dup, ('这些骨在链条表里出现了不止一次', dup[:5])

HASW = {}
def has_w(n):
    if n not in HASW: HASW[n] = B[n]['w'] > 0 or any(has_w(k) for k in KIDS.get(n, []))
    return HASW[n]
def follow_full(first):
    # 从首节顺着子骨往下走(不算没权重的末端小骨, 比如 *錘、*先), 碰到分叉就停
    # 别的链的首节不算分叉(比如裙摆中间挂着一条单独登记的飘带, 裙摆照样往下走)
    seq = [first]
    while True:
        ks = [k for k in KIDS.get(seq[-1], []) if has_w(k) and k not in ALLROOTS]
        if len(ks) != 1: break
        seq.append(ks[0])
    ks = KIDS.get(seq[-1], [])
    if len(ks) == 1 and not has_w(ks[0]) and '錘' not in ks[0]: seq.append(ks[0])   # 末端骨, 只当最后一节的尾
    return seq
def follow(first):
    seq = follow_full(first)
    while len(seq) > 1 and B[seq[-1]]['w'] == 0: seq.pop()
    return seq

NCOUNT = {}
for en in ENT:
    if len(en['roots']) == 1: NCOUNT[en['name']] = NCOUNT.get(en['name'], 0) + 1
def mark(n): return bool(re.search(r'([._](L|R)$)|左|右|Left|Right', n))
def suf(r, en):
    # 首节骨名本身带左右标记, 或者两行单条的链用了同一个名字(左右一对), 才按所在一侧加 .L/.R
    return side(B[r]['h'][0]) if (mark(r) or (len(en['roots']) == 1 and NCOUNT[en['name']] > 1)) else ''
def names_for(en):
    rs = en['roots']; nm = en['name']
    if len(rs) == 1: return {rs[0]: nm + suf(rs[0], en)}
    if en['kind'] != '裙摆':
        return {r: '%s_%02d%s' % (nm, i+1, suf(r, en)) for i, r in enumerate(rs)}
    # 裙摆一圈: 正前 = 00, 左右各自从前往后编号 01、02 …, 正后 = 左边个数 + 1, 左右同号互为镜像
    # 角度绕身体竖轴(腰的位置)算; 只在背后的一片(披风)也能按离正后方的远近排出镜像对
    cy = (h('下半身').y + h('上半身').y) / 2
    ang = {r: math.atan2(abs(B[r]['h'][0]), -(B[r]['h'][1] - cy)) for r in rs}
    L = sorted([r for r in rs if side(B[r]['h'][0]) == '.L'], key=ang.get)
    R = sorted([r for r in rs if side(B[r]['h'][0]) == '.R'], key=ang.get)
    out = {r: '%s_%02d.L' % (nm, i+1) for i, r in enumerate(L)}
    out.update({r: '%s_%02d.R' % (nm, i+1) for i, r in enumerate(R)})
    for r in rs:
        if r not in out: out[r] = '%s_%02d' % (nm, 0 if ang[r] < math.pi / 2 else len(L) + 1)
    return out

def parent_of(mmd):
    n = B[mmd]['p']
    while n:
        if n in MAP: return MAP[n]
        n = B[n]['p']
    return 'spine'

HR = {HEAD, NECK}
JOBS = []
for en in ENT:
    nm = names_for(en)
    for r in en['roots']: JOBS.append((depth(r), en, r, nm[r]))
JOBS.sort(key=lambda j: (j[0], j[1]['k']))
CHAINS = []; SPL = []
for _, en, r, base in JOBS:
    par = en['opt'].get('父级')
    if par:
        par = WORD.get(par, MAP.get(par, par))
        assert par in {s['n'] for s in S}, ('链条表第 %d 行: 父级「%s」不存在' % (en['k'], en['opt']['父级']))
    else:
        par = parent_of(r)
    full = follow_full(r); seq = follow(r)
    hr = par in HR or en['kind'] == '头发'
    names = []
    for i, bn in enumerate(seq):
        cn = base.rsplit('.', 1) if base.endswith(('.L', '.R')) else [base, '']
        nm = cn[0] + ('' if i == 0 else '.%03d' % i) + ('.' + cn[1] if cn[1] else '')
        if en['kind'] == '裙摆':
            tl = h(full[i+1]) if i + 1 < len(full) else t(bn)
            add(nm, h(bn), tl, par if i == 0 else names[-1], T_SK0 if i == 0 else T_SK1, [COLS['裙摆']], 'R', i > 0, bn, hr)
        else:
            tm = (T_HAIR0 if i == 0 else T_HAIR1) if en['kind'] == '头发' else (T_ACC0 if i == 0 else T_ACC1)
            conn = i > 0 and (h(bn) - t(seq[i-1])).length < 1e-4
            add(nm, h(bn), t(bn), par if i == 0 else names[-1], tm, [COLS[en['kind']]], 'R', conn, bn, hr)
        names.append(nm)
        if hr: HR.add(nm)
    for bn in full[len(seq):]: MAP[bn] = names[-1]
    CHAINS.append(dict(行=en['k'], 名字=names[0], 类型=en['kind'], 节数=len(names), 首节=r, 父级=par))
    if en['kind'] == '裙摆': SPL.append((names[0], en['opt'].get('中段点', 1), en['name']))

# ---------- 检查: 有权重的 MMD 骨必须都有去处, 没有就写链条草稿 ----------
mapped = set(VG) | {g for v in LIMB.values() for g in v}
miss = sorted([n for n, b in B.items() if b['w'] > 0 and n not in mapped], key=nat)
if miss:
    # 往上找到第一根已经有去处的骨, 它下面那根就是链条首节; 链条顺下去还有分叉的, 分叉再各算一条
    sim = dict(MAP); rts = {}; left = set(miss)
    while left:
        new = {}
        for n in sorted(left, key=nat):
            r = n
            while B[r]['p'] and B[r]['p'] not in sim: r = B[r]['p']
            new.setdefault(r, sim[B[r]['p']] if B[r]['p'] else 'spine')
        for r, a in new.items():
            rts[r] = a
            for bn in follow(r):
                sim[bn] = r; left.discard(bn)
            left.discard(r)
    groups = {}
    for r in sorted(rts, key=nat): groups.setdefault(re.sub(r'\d+', '', r), []).append(r)
    lines = []; used_names = {e[0] for e in CFG['链条']}
    def top(a):
        while a in rts: a = rts[a]
        return a
    for sk, rs in groups.items():
        par = rts[rs[0]]; tp = top(par)
        def nsegs(r): return len(follow(r))
        segs = sorted({nsegs(r) for r in rs})
        under_head = tp in HR or tp in (HEAD, NECK)
        kind = '头发' if under_head else ('裙摆' if len(rs) >= 6 and tp in ('spine', 'spine.001') and min(segs) >= 3 else '饰品')
        spec = rs[0]
        if len(rs) > 1:
            # 能用一个带 * 的写法正好匹配这一组就用 *, 不然列出每条的首节
            spec = rs
            toks = [re.split(r'(\d+)', r) for r in rs]
            cands = []
            for L in sorted({len(x) for x in toks}, reverse=True):
                same = [x for x in toks if len(x) == L]
                cands.append(''.join(('*' if i % 2 and len({x[i] for x in same}) > 1 else same[0][i]) for i in range(L)))
                cands.append(''.join(('*' if i % 2 else same[0][i]) for i in range(L)))
            for pat in cands:
                rx = re.compile('^' + re.escape(pat).replace(r'\*', r'\d*') + '$')
                got = sorted([n for n in B if rx.match(n) and not (B[n]['p'] and rx.match(B[n]['p']))], key=nat)
                if got == rs:
                    spec = pat; break
        name = re.sub(r'[._](L|R)$', '', sk).strip('_-. ') or kind
        k2 = 2
        while name in used_names: name = re.sub(r'\d+$', '', name) + str(k2); k2 += 1   # 两组猜出同名(前飾/前飾_1)时编号, 不然第 2 步报名字重复
        used_names.add(name)
        sp = ('"%s"' % spec) if isinstance(spec, str) else '[' + ', '.join('"%s"' % x for x in spec) + ']'
        cnt = ('%d 条, ' % len(rs)) if len(rs) > 1 else ''
        nodes = ('%d 节' % segs[0]) if len(segs) == 1 else ('%d~%d 节' % (segs[0], segs[-1]))
        lines.append('    ("%s", %s, "%s"),    # %s%s, 挂在 %s' % (name, sp, kind, cnt, nodes, NAMEW.get(par, par)))
    txt = ('# 链条草稿: 复制下面这几行, 粘贴到 00_运行.py 的 链条 = [ ] 中间\n'
           '# 名字可以改成中文(比如 后发、裙摆); 类型猜错了就改: 头发 / 饰品 / 裙摆\n'
           '# 已经填好的行不会出现在这里, 这里只列还没进表的\n' + '\n'.join(lines) + '\n')
    open(os.path.join(OUT, '链条草稿.txt'), 'w', encoding='utf-8').write(txt)
    print(txt)
    print('还有 %d 根带权重的骨没进链条表(共 %d 行草稿), 草稿已写到 %s' % (len(miss), len(lines), os.path.join(OUT, '链条草稿.txt')))
    raise AssertionError('链条表还没填完: 把草稿复制进 链条 = [ ], 再运行一次第 2 步')

# ---------- 建骨 ----------
for o in bpy.context.view_layer.objects: o.select_set(False)
bpy.context.view_layer.objects.active = obj; obj.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')
eb = data.edit_bones
for e in list(eb): eb.remove(e)
HEAD_C = (h('頭') + t('頭')) / 2 - Vector((0, 0, 0.03))
for s in S:
    e = eb.new(s['n']); e.head = s['h']; e.tail = s['t']
for s in S:
    if s['p']:
        e = eb[s['n']]; e.parent = eb[s['p']]; e.use_connect = s['conn']
for s in S:
    e = eb[s['n']]
    if s['roll'] == 'R':   # 链条: Z 轴径向朝外(头部按头中心, 其余按身体竖轴)
        mid = (e.head + e.tail) / 2
        v = (mid - HEAD_C) if s['hr'] else Vector((mid.x, mid.y - 0.02, 0))
    else:
        v = Vector(s['roll'])
    if v.length > 1e-6: e.align_roll(v)
if HAS_EYE:
    # 眼睛总控 + 左右目标点: 目标点在各自眼睛正前方 18cm, 两眼平行(静止时眼睛不转); 挪总控两眼转得一样
    Y = min(eb['eye.L'].head.y, eb['eye.R'].head.y) - 0.18; tg = {}
    for s in 'LR':
        e = eb['eye.'+s]; tg[s] = Vector((e.head.x, Y, e.head.z))
    z = (tg['L'].z + tg['R'].z) / 2
    c = eb.new('eye_common'); c.head = Vector((0, Y, z)); c.tail = Vector((0, Y - 0.05, z)); c.parent = eb[HEAD]; c.align_roll(Vector(UP))
    for s in 'LR':
        b = eb.new('eye_target.'+s); b.head = tg[s]; b.tail = tg[s] + Vector((0, -0.02, 0)); b.parent = c; b.align_roll(Vector(UP))
bpy.ops.object.mode_set(mode='OBJECT')

# ---------- 抄 Rigify 类型/参数, 分集合 ----------
def copy_params(sp, dp):
    for k, prop in sp.bl_rna.properties.items():
        if k in ('rna_type', 'name') or (prop.is_readonly and prop.type != 'COLLECTION'): continue
        try:
            if prop.type == 'COLLECTION':      # 集合引用(fk_coll_refs 等)按名字抄
                dc = getattr(dp, k); dc.clear()
                for it in getattr(sp, k): dc.add().name = it.name
            else:
                setattr(dp, k, getattr(sp, k))
        except Exception: pass
cols = {c.name: c for c in data.collections_all}
for s in S:
    pb = obj.pose.bones[s['n']]; b = data.bones[s['n']]; tp = src.pose.bones[s['tmpl']]
    pb.rigify_type = tp.rigify_type
    if tp.rigify_type: copy_params(tp.rigify_parameters, pb.rigify_parameters)
    for c in list(b.collections): c.unassign(b)
    for c in s['cols']: cols[c].assign(b)
    pb.rotation_mode = tp.rotation_mode
if HAS_EYE:
    for n in ('eye_common', 'eye_target.L', 'eye_target.R'):
        pb = obj.pose.bones[n]; b = data.bones[n]
        pb.rigify_type = 'basic.super_copy'; p = pb.rigify_parameters
        p.make_control = True; p.make_deform = False; p.make_widget = True; p.super_copy_widget_type = 'circle'
        for c in list(b.collections): c.unassign(b)
        cols['eye'].assign(b)
    for s in 'LR':
        obj.pose.bones['eye.'+s].rigify_parameters.make_deform = True
obj.pose.bones['spine'].rigify_parameters.pivot_pos = 1          # 枢轴在腰(下半身和上半身之间)
for pb in obj.pose.bones:
    # 手指弯曲轴固定为 X(上面已把 Z 对准掌心). automatic 会按三节的弯折平面推滚转, MMD 手指几乎是直的, 推歪了手指侧着弯
    if pb.rigify_type == 'limbs.super_finger': pb.rigify_parameters.primary_rotation_axis = 'X'
    # 腿同理固定 x: automatic 按膝盖偏离髋-踝连线推轴, 膝盖往内偏的模型 IK 一蹲两膝交叉
    # 手臂也固定 x(上面把 Z 对准正前, 手肘朝后弯): MMD 手臂常常几乎是直的(静止只弯 1~3mm), automatic 按这点弯推轴, 推歪了手肘朝前下弯
    if pb.rigify_type in ('limbs.leg', 'limbs.arm'): pb.rigify_parameters.rotation_axis = 'x'
for first, mid, _ in SPL:                                          # 样条中段控制点(默认 1 个)
    obj.pose.bones[first].rigify_parameters.sik_mid_controls = int(mid)
data.use_mirror_x = MIRROR
# 骨位自检: 每根带权重的骨都应该落在它对应的 MMD 骨上
bad = [(s['n'], g) for s in S for g, d in VG.items() if d == 'DEF-' + s['n'] and g in B
       and (data.bones[s['n']].head_local - h(g)).length > 1e-4 and s['n'] not in ('spine', NECK)]
assert not bad, ('骨位和 MMD 骨对不上', bad[:5])

json.dump(dict(VG=VG, LIMB=LIMB), open(os.path.join(OUT, "vgmap.json"), 'w', encoding='utf-8'), ensure_ascii=False, indent=0)
hair = [c['名字'] for c in CHAINS if c['类型'] == '头发'] + [c['名字'] for c in CHAINS if c['类型'] == '饰品']
json.dump(dict(链条=CHAINS, 样条前缀=sorted({p for _, _, p in SPL}), 骨形来源=hair[0] if hair else ''),
          open(os.path.join(OUT, "链条信息.json"), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
bpy.data.libraries.write(os.path.join(OUT, "metarig.blend"), {obj}, fake_user=False)
print('metarig 骨数', len(data.bones), ', 链条', len(CHAINS), '条:')
by = {}
for c in CHAINS: by.setdefault(c['行'], []).append(c)
for k in sorted(by):
    cs = by[k]
    print('  第 %d 行 %s: %s%s, 每条 %s 节, 挂在 %s' % (k, cs[0]['类型'], cs[0]['名字'], (' 等 %d 条' % len(cs)) if len(cs) > 1 else '',
          '/'.join(sorted({str(c['节数']) for c in cs})), NAMEW.get(cs[0]['父级'], cs[0]['父级'])))

# ---------- 后台试生成一次 ----------
import addon_utils
if not addon_utils.check('rigify')[1]: addon_utils.enable('rigify', default_set=False)
from rigify import generate
for o in bpy.context.view_layer.objects: o.select_set(False)
bpy.context.view_layer.objects.active = obj; obj.select_set(True)
generate.generate_rig(bpy.context, obj)
rig = obj.data.rigify_target_rig
assert rig and len(rig.data.bones) > 100, '试生成失败'
print('试生成通过: rig %d 根骨, 其中变形骨 %d' % (len(rig.data.bones), sum(1 for b in rig.data.bones if b.use_deform)))
print('下一步: 步骤 = "3"')
print('▶完成')
