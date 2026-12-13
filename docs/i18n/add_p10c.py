#!/usr/bin/env python3
"""Add P10c new strings (ids 3600+) to items.json + out6.jsonl.

Translations keyed by (file, distinctive substring of the English src).
Run from ~/workspace/projects/sp-i18n.
"""
import json, os, re, sys

DATA = os.path.dirname(os.path.abspath(__file__))
items = json.load(open(os.path.join(DATA, 'items.json')))
have = {i['src'] for i in items}
d = json.load(open(os.path.join(DATA, 'candidates.json')))
want = {'backward.rs', 'cable.rs', 'stage.rs', 'ui/nx/p10.rs', 'ui/nx/p10b.rs', 'ui/nx/registry_data.rs'}

# (file, substring) -> zh ; '=' keeps the English (internal name)
TR = [
 ('backward.rs', 'JTG/T 3365-01-2020 §3.3.2 strand minimum', 'JTG/T 3365-01-2020 §3.3.2 钢绞线最低标准强度 1770 MPa（钢丝 1670 MPa）——已核实'),
 ('backward.rs', 'K service 2.5 / K construction 2.0', 'K 成桥值 2.5 / K 施工值 2.0——JTG/T 3365-01-2020（施工阶段），二手核实（DB32/T 1367-2009 §9.5.2 印证）'),
 ('backward.rs', 'cable force check: fpk must be > 0', '索力限值检查：fpk 必须 > 0'),
 ('backward.rs', 'cable force check: safety factors must be > 0', '索力限值检查：安全系数必须 > 0'),
 ('backward.rs', 'closure adjustment: weights must be', '合龙调整：权重必须 ≥ 0，且不能全为 0'),
 ('backward.rs', 'closure adjustment loads must be finite', '合龙调整荷载必须为有限值'),
 ('backward.rs', 'closure adjustment: no closure', '合龙调整：施工阶段序列中未找到合龙段（连接两个已架设部分的阶段）'),
 ('backward.rs', 'counterweight', '='),
 ('backward.rs', 'jacking', '='),
 ('backward.rs', 'Backward CS: cable force closure is a minimum-norm', '倒拆：索力合龙为最小范数最小二乘折中（影响矩阵秩亏——例如塔梁支座连接使首对索静定）；索合龙误差 {:.2e}。如需精确合龙请用塔梁固结。'),
 ('backward.rs', 'counterweight node {}', 'counterweight node {}'),
 ('backward.rs', 'jacking nodes {}', 'jacking nodes {}'),
 ('ui/nx/p10.rs', 'Tower–deck connection', '塔梁连接'),
 ('ui/nx/p10.rs', 'Bearing', '支座'),
 ('ui/nx/p10.rs', 'default: rigid tower–deck connection', '默认：塔梁固结——倒拆精确闭合'),
 ('ui/nx/p10.rs', 'bearing: first stay pair statically determinate', '支座：首对索静定——倒拆用最小范数最小二乘（有提示）'),
 ('ui/nx/p10b.rs', 'Cable force limit check', '索力限值检查'),
 ('ui/nx/p10b.rs', 'T ≤ fpk·A/K (installation', 'T ≤ fpk·A/K（安装与架设：K 取施工值；成桥：K 取成桥值）——仅显示，不强制'),
 ('ui/nx/p10b.rs', 'K service (completed bridge)', 'K 成桥值（成桥）'),
 ('ui/nx/p10b.rs', 'K construction', 'K 施工值'),
 ('ui/nx/p10b.rs', 'Limit installation forces in the closure solve', '在合龙求解中限制安装索力'),
 ('ui/nx/p10b.rs', 't ≤ fpk·A/K construction as inequality', '以 t ≤ fpk·A/K（施工值）为不等式约束（LDP / NNLS），需合龙迭代'),
 ('ui/nx/p10b.rs', 'Closure adjustment', '合龙调整'),
 ('ui/nx/p10b.rs', 'Counterweight (vertical force', '合龙压重（合龙前施加于合龙端部的竖向力，合龙后拆除）'),
 ('ui/nx/p10b.rs', 'Jacking (horizontal force pair', '顶推（跨合龙段的水平力对，合龙后释放）'),
 ('ui/nx/p10b.rs', 'Extra unknowns of the closure solve', '合龙求解的附加未知量（按安装张力加权最小二乘），需合龙迭代。默认关闭。'),
 ('ui/nx/p10b.rs', 'Counterweight downward only', '压重仅向下'),
 ('ui/nx/p10b.rs', 'factor ≥ 0 (a ballast cannot pull up)', '系数 ≥ 0（压重只能向下压）；关闭时可正可负（如起吊 / 下拉千斤顶）'),
 ('ui/nx/p10b.rs', 'Weight: cable forces', '权重：索力'),
 ('ui/nx/p10b.rs', 'Weight: girder end forces', '权重：梁端力'),
 ('ui/nx/p10b.rs', 'Weight: reactions', '权重：支座反力'),
 ('ui/nx/p10b.rs', 'rows scaled by max |target|', '各行按 max |target| 归一（索：max |N|；梁 / 支座：最大端部力）——工程取值，非规范值'),
 ('ui/nx/p10b.rs', ' — at its lower bound', '——已达下限'),
 ('ui/nx/p10b.rs', 'Max erection T (N)', '最大架设 T（N）'),
 ('ui/nx/p10b.rs', 'T allow constr. (N)', '容许 T 施工值（N）'),
 ('ui/nx/p10b.rs', 'Install / allow', '安装 / 容许'),
 ('ui/nx/p10b.rs', 'Erection / allow', '架设 / 容许'),
 ('ui/nx/p10b.rs', 'T allow service (N)', '容许 T 成桥值（N）'),
 ('ui/nx/p10b.rs', 'Final / allow', '成桥 / 容许'),
 ('ui/nx/p10b.rs', 'Limit', '限值'),
 ('ui/nx/p10b.rs', ' (at limit)', '（已达限值）'),
 ('ui/nx/registry_data.rs', 'P10b: linear dismantling', 'P10b：由未知荷载系数（ULF）成桥状态线性倒拆：安装张拉力、预拱度、合龙残差、无应力长度，可选正装–倒拆索力闭合；正装按张拉力（张拉至 N）或无应力长度安装索；不支持徐变 / 收缩、架设中拆除和几何非线性（部分实现）；P10c：安装索力限值检查 fpk·A/K（OK / NG 列，可选合龙求解中的安装索力上限），合龙段压重 / 顶推未知量（加权最小二乘，默认关闭），最小二乘合龙提示'),
 ('stage.rs', "closure adjustment: node {} not found", '合龙调整：节点 {} 未找到'),
 ('stage.rs', "closure adjustment: stage '{name}' not found", '合龙调整：施工阶段“{name}”未找到'),
 ('ui/nx/p10b.rs', 'Backward CS: cable force limit check', '倒拆：索力限值检查——{n} 根索中有 {ng} 项 NG（T > fpk·A/K）'),
 ('ui/nx/p10b.rs', 'Backward CS: {} installation forces at the limit', '倒拆：{} 根安装索力达到 fpk·A/K 施工限值——目标索力不可达（索合龙误差 {:.2e}）'),
 ('ui/nx/p10b.rs', 'Closure adjustment: cable / girder / reaction closure', '合龙调整：索 / 梁 / 支座合龙残差 {:.2e} / {:.2e} / {:.2e}（无调整）→ {:.2e} / {:.2e} / {:.2e}（有调整）'),
 ('ui/nx/p10b.rs', 'nodes {:?}: {} kN (applied {}, removed {})', '{} 节点 {:?}：{} kN（施加于 {}，拆除于 {}）{}'),
 ('ui/nx/p10b.rs', 'Cable force limit (fpk {:.0} MPa', '索力限值（fpk {:.0} MPa，K 成桥 {}，K 施工 {}）：{n} 根索，{ng} 项 NG，最大比值 {worst:.3}{}'),
 ('ui/nx/p10b.rs', ' — limits in the closure solve:', '——合龙求解已设限：{} 根安装索力达到限值'),
 ('ui/nx/p10b.rs', 'The target cable forces cannot be reached', '在安装索力限值内无法达到目标索力（单元 {:?}）：索合龙误差 {:.2e}。'),
]

def unescape(s):
    return s.encode('utf-8').decode('unicode_escape').replace('\\"', '"') if '\\' in s else s

def logical(src):
    # candidates keys are source-escaped literals; decode the standard escapes
    out = []
    i = 0
    while i < len(src):
        c = src[i]
        if c == '\\' and i + 1 < len(src):
            n = src[i + 1]
            out.append({ 'n': '\n', 't': '\t', 'r': '\r', '\\': '\\', '"': '"', "'": "'" }.get(n, '\\' + n))
            i += 2
        else:
            out.append(c); i += 1
    return ''.join(out)

TR.sort(key=lambda t: -len(t[1]))
new_items, out6, used = [], [], set()
nid = len(items)
for kind in ('plain', 'fmt'):
    for src, locs in d[kind].items():
        f = locs[0].split(':')[0]
        if f not in want or src in have:
            continue
        zh = None
        for (tf, sub), z in [( (t[0], t[1]), t[2]) for t in TR]:
            if tf == f and sub in src:
                zh = z; used.add((tf, sub)); break
        if zh is None:
            print('NO TRANSLATION:', kind, locs[0], repr(src[:80])); continue
        new_items.append({'kind': kind, 'src': src, 'text': logical(src), 'loc': locs[0], 'n': len(locs), 'id': nid})
        out6.append({'id': nid, 'kind': kind, 'zh': zh})
        nid += 1
unused = [(t[0], t[1]) for t in TR if (t[0], t[1]) not in used]
print('new items:', len(new_items), 'unused translations:', unused)
items.extend(new_items)
json.dump(items, open(os.path.join(DATA, 'items.json'), 'w'), ensure_ascii=False)
with open(os.path.join(DATA, 'out6.jsonl'), 'w') as fh:
    for o in out6:
        fh.write(json.dumps(o, ensure_ascii=False) + '\n')
