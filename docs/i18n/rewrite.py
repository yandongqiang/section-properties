#!/usr/bin/env python3
"""Rewrite viewport-poc sources to route UI strings through the i18n layer.

* plain literal passed directly to an egui text API (label, button,
  on_hover_text, RichText::new, Window::new, …) → `tr("…")`
* `format!("…", …)` whose template has a Chinese translation →
  `trf!("…", "中文…", …)` — in UI files everywhere except id/key contexts,
  in model files only in error / message contexts.

usage: rewrite.py [--table zh.json] [--only file ...] [--exclude file ...] [--dry]
Idempotent: literals already inside tr(...) / trf!(...) are left alone.
"""
import json, os, re, sys, argparse
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scan import scan
from extract import test_start, SKIP_CTX

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.environ.get('VP_SRC', os.path.join(HERE, '..', '..', 'apps', 'viewport-poc', 'src'))
DATA = os.environ.get('I18N_DATA', HERE)

# callee (last path segment, or full path) → argument positions holding text
WRAP = {
    'label': {0}, 'button': {0}, 'small_button': {0}, 'heading': {0}, 'strong': {0}, 'weak': {0},
    'monospace': {0}, 'code': {0}, 'hyperlink_to': {0}, 'selectable_label': {1}, 'checkbox': {1},
    'radio': {1}, 'radio_value': {2}, 'selectable_value': {2}, 'toggle_value': {1},
    'on_hover_text': {0}, 'on_disabled_hover_text': {0}, 'on_hover_text_at_pointer': {0},
    'menu_button': {0}, 'collapsing': {0}, 'selected_text': {0}, 'hint_text': {0},
    'suffix': set(), 'prefix': set(),
    'RichText::new': {0}, 'egui::RichText::new': {0}, 'Label::new': {0}, 'egui::Label::new': {0},
    'Button::new': {0}, 'egui::Button::new': {0}, 'Checkbox::new': {1}, 'egui::Checkbox::new': {1},
    'SelectableLabel::new': {1}, 'egui::SelectableLabel::new': {1},
    'Window::new': {0}, 'egui::Window::new': {0}, 'CollapsingHeader::new': {0},
    'egui::CollapsingHeader::new': {0}, 'ComboBox::from_label': {0}, 'egui::ComboBox::from_label': {0},
    'theme::small': {0}, 'theme::header': {0}, 'theme::body': {0}, 'small': {0}, 'header': {0}, 'body': {0},
    'AppMessage::info': {0}, 'AppMessage::warning': {0}, 'AppMessage::error': {0},
}
# contexts where a format! result is a user-facing message even in model files
MSG_CTX = {'Err', 'AppMessage::info', 'AppMessage::warning', 'AppMessage::error', 'info', 'warning',
           'error', 'map_err', 'ok_or', 'ok_or_else', 'InvalidOperation', 'EditError::InvalidOperation',
           'Some', 'push'}
FMT_SKIP = SKIP_CTX | {'write!', 'writeln!', 'print!', 'eprint!', 'format_args!', 'Id::new', 'egui::Id::new',
                       'id_salt', 'from_id_salt', 'push_id', 'id', 'id_source', 'make_persistent_id'}

def is_ui(rel):
    return rel.startswith('ui/') or rel == 'main.rs'

def rust_lit(s):
    return '"' + s.replace('\\', '\\\\').replace('"', '\\"').replace('\n', '\\n').replace('\t', '\\t') + '"'

def load_table():
    items = json.load(open(os.path.join(DATA, 'items.json')))
    zh = {}
    for f in sorted(os.listdir(DATA)):
        if re.fullmatch(r'out\d+\.jsonl', f):
            for l in open(os.path.join(DATA, f)):
                l = l.strip()
                if l:
                    d = json.loads(l)
                    zh[d['id']] = d['zh']
    fmt = {}
    for it in items:
        z = zh.get(it['id'])
        if it['kind'] == 'fmt' and z and z != '=':
            fmt[it['src']] = z
    return fmt

def callee_pos(src, lit_start):
    """Start index of the `name!(`/`name(` callee whose '(' precedes lit_start."""
    k = lit_start - 1
    while k >= 0 and src[k] in ' \t\n':
        k -= 1
    return k  # index of '(' or ','

def rewrite_file(path, rel, fmt, stats):
    src = open(path, encoding='utf-8').read()
    ts = test_start(src)
    edits = []
    ui = is_ui(rel)
    for st, en, v, ctx, raw in scan(src):
        if st >= ts or raw:
            continue
        name, argpos, outer = ctx
        if not re.search(r'[A-Za-z]{2}', v):
            continue
        # format! template?
        if name == 'format!' and argpos == 0:
            if v not in fmt:
                continue
            if outer in FMT_SKIP or outer.split('::')[-1] in FMT_SKIP:
                continue
            if not ui and not (outer in MSG_CTX or outer.split('::')[-1] in MSG_CTX):
                continue
            k = callee_pos(src, st)
            if src[k] != '(':
                continue
            m = re.search(r'format!\s*$', src[:k])
            if not m:
                continue
            edits.append((m.start(), m.end(), 'trf!'))
            edits.append((en, en, ', ' + rust_lit(fmt[v])))
            stats['fmt'] += 1
            continue
        if not ui and name not in ('AppMessage::info', 'AppMessage::warning', 'AppMessage::error'):
            continue
        pos = WRAP.get(name) or WRAP.get(name.split('::')[-1])
        if not pos or argpos not in pos:
            continue
        # literal must be the whole argument: next non-space char is ',' or ')'
        j = en
        while j < len(src) and src[j] in ' \t\n':
            j += 1
        k = callee_pos(src, st)
        if src[k] not in '(,' or j >= len(src) or src[j] not in ',)':
            continue
        edits.append((st, st, 'tr('))
        edits.append((en, en, ')'))
        stats['plain'] += 1
    if not edits:
        return False
    edits.sort(key=lambda e: (e[0], e[1]), reverse=True)
    out = src
    for a, b, rep in edits:
        out = out[:a] + rep + out[b:]
    # imports
    need_tr = 'tr(' in ''.join(e[2] for e in edits)
    need_trf = any(e[2] == 'trf!' for e in edits)
    crate = 'viewport_poc' if ui else 'crate'
    lines = []
    if need_tr and not re.search(r'^use [\w:]*i18n::(\{[^}]*\btr\b|tr\b)', out, re.M):
        lines.append(f'use {crate}::i18n::tr;')
    if need_trf and not re.search(r'^use [\w:]*\btrf\b;', out, re.M):
        lines.append(f'use {crate}::trf;')
    if lines:
        m = None
        for m in re.finditer(r'^use [^;]*;\n', out[:ts if ts < len(out) else len(out)], re.M | re.S):
            pass
        if m:
            at = m.end()
        else:
            mm = re.match(r'(?:\s*//[!/][^\n]*\n)*\s*', out)
            at = mm.end()
        out = out[:at] + '\n'.join(lines) + '\n' + out[at:]
    open(path, 'w', encoding='utf-8').write(out)
    return True

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--only', nargs='*')
    ap.add_argument('--exclude', nargs='*', default=[])
    a = ap.parse_args()
    fmt = load_table()
    stats = {'plain': 0, 'fmt': 0}
    changed = []
    for d, _, fs in os.walk(ROOT):
        for f in fs:
            if not f.endswith('.rs') or f.endswith('_tests.rs') or 'i18n' in d:
                continue
            p = os.path.join(d, f)
            rel = os.path.relpath(p, ROOT)
            if a.only and rel not in a.only:
                continue
            if rel in a.exclude:
                continue
            if rewrite_file(p, rel, fmt, stats):
                changed.append(rel)
    print(stats, len(changed), 'files')


# ── pass 2: non-literal label arguments ────────────────────────────────
METHODS2 = {'label': 0, 'button': 0, 'small_button': 0, 'strong': 0, 'heading': 0, 'weak': 0,
            'on_hover_text': 0, 'selected_text': 0, 'selectable_label': 1, 'selectable_value': 2,
            'radio_value': 2, 'checkbox': 1, 'collapsing': 0, 'menu_button': 0, 'radio': 1}
CTORS2 = {'Window::new': 0, 'CollapsingHeader::new': 0, 'Button::new': 0, 'Label::new': 0,
          'RichText::new': 0, 'SelectableLabel::new': 1}
NO_WRAP = re.compile(r'^\s*("|r#?"|tr\(|trs\(|trf!|format!|theme::|egui::RichText|RichText|egui::WidgetText|'
                     r'&mut |\||move |\d|egui::Image|icons::|text\b|rich\b|job\b|galley\b|title\b|-|\(|\[|true|false)')

def split_args(src, i):
    """i = index just after '('; return list of (start, end) arg spans and close index."""
    spans = []; depth = 0; start = i; j = i
    while j < len(src):
        c = src[j]
        if c == '"':
            j += 1
            while src[j] != '"':
                j += 2 if src[j] == '\\' else 1
        elif c == "'" and re.match(r"'(\\.|[^\\'])'", src[j:j+4]):
            j += len(re.match(r"'(\\.|[^\\'])'", src[j:j+4]).group(0)) - 1
        elif c in '([{':
            depth += 1
        elif c in ')]}':
            if depth == 0:
                spans.append((start, j)); return spans, j
            depth -= 1
        elif c == ',' and depth == 0:
            spans.append((start, j)); start = j + 1
        elif src.startswith('//', j):
            j = src.find('\n', j)
        j += 1
    return spans, j

def pass2(path, rel, stats):
    src = open(path, encoding='utf-8').read()
    ts = test_start(src)
    edits = []
    anyrecv = ('on_hover_text', 'selected_text')
    uirecv = [k for k in METHODS2 if k not in anyrecv]
    pat = re.compile(r'(\bui\s*\.\s*(%s)|\.\s*(%s)|\b((?:egui::)?(?:%s)))\s*\(' % ('|'.join(uirecv), '|'.join(anyrecv), '|'.join(CTORS2)))
    for m in pat.finditer(src, 0, ts):
        # skip fn definitions
        line_start = src.rfind('\n', 0, m.start()) + 1
        if re.match(r'\s*(pub(\([^)]*\))?\s+)?fn ', src[line_start:m.start()+1]):
            continue
        name = m.group(2) or m.group(3) or m.group(4).replace('egui::', '')
        pos = METHODS2.get(name, CTORS2.get(name))
        spans, close = split_args(src, m.end())
        if pos is None or pos >= len(spans):
            continue
        a, b = spans[pos]
        arg = src[a:b]
        if not arg.strip() or NO_WRAP.match(arg):
            continue
        lead = len(arg) - len(arg.lstrip()); trail = len(arg) - len(arg.rstrip())
        edits.append((a + lead, a + lead, 'trs('))
        edits.append((b - trail, b - trail, ')'))
        stats['expr'] += 1
    if not edits:
        return False
    edits.sort(key=lambda e: e[0], reverse=True)
    out = src
    for x, y, rep in edits:
        out = out[:x] + rep + out[y:]
    if not re.search(r'^use [\w:]*i18n::(\{[^}]*\btrs\b|trs\b)', out, re.M):
        mm = None
        for mm in re.finditer(r'^use [^;]*;\n', out, re.M | re.S):
            if mm.start() > ts: break
            last = mm
        at = last.end() if mm else 0
        out = out[:at] + 'use viewport_poc::i18n::trs;\n' + out[at:]
    open(path, 'w', encoding='utf-8').write(out)
    return True

def main2(only, exclude):
    stats = {'expr': 0}; n = 0
    for d, _, fs in os.walk(ROOT):
        for f in fs:
            p = os.path.join(d, f); rel = os.path.relpath(p, ROOT)
            if not f.endswith('.rs') or f.endswith('_tests.rs') or not is_ui(rel):
                continue
            if (only and rel not in only) or rel in exclude or rel in ('ui/theme.rs', 'ui/fonts.rs'):
                continue
            n += pass2(p, rel, stats)
    print(stats, n, 'files')

if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == 'pass2':
        ex = sys.argv[2:]
        main2(None, ex)
    else:
        main()
