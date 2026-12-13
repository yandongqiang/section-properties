#!/usr/bin/env python3
"""Extract candidate UI strings (plain + format) from viewport-poc sources."""
import json, re, sys, os, collections
sys.path.insert(0, os.path.dirname(__file__))
from scan import scan

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'apps', 'viewport-poc', 'src')
SKIP_CTX = {'assert!', 'assert_eq!', 'assert_ne!', 'debug_assert!', 'debug_assert_eq!', 'serde', 'contains',
            'starts_with', 'ends_with', 'strip_prefix', 'strip_suffix', 'split', 'get_uniform_location',
            'eprintln!', 'println!', 'expect', 'panic!', 'unreachable!', 'id_salt', 'from_id_salt', 'id_source',
            'push_id', 'Id::new', 'new_with_id', 'include_str!', 'include_bytes!', 'env!', 'concat!', 'matches!',
            'get', 'remove', 'insert', 'replace', 'find', 'rename', 'join', 'trim_start_matches', 'parse',
            'contains_key', 'entry', 'unimplemented!', 'todo!', 'cfg', 'cfg_attr', 'allow', 'deprecated',
            'doc', 'derive', 'rename_all', 'alias', 'default', 'skip_serializing_if', 'var', 'set_var', 'file',
            'write!', 'writeln!', 'log', 'fuzzy_score', 'search', 'starts', 'with_extension', 'Path::new', 'PathBuf::from'}

def test_start(src):
    m = re.search(r'#\[cfg\(test\)\]\s*\n\s*(pub(\(crate\))?\s+)?mod\s+\w+\s*\{', src)
    return m.start() if m else len(src)

def files():
    out = []
    for d, _, fs in os.walk(ROOT):
        for f in fs:
            if f.endswith('.rs') and not f.endswith('_tests.rs') and 'tests' not in d.split('/'):
                out.append(os.path.join(d, f))
    return sorted(out)

def is_candidate(v):
    if not re.search(r'[A-Za-z]{2}', v):
        return False
    if re.fullmatch(r'[a-z0-9_.\-/:#]+', v) and re.search(r'[_./:#]|\d', v):  # identifiers / keys / paths
        return False
    if ' ' not in v and re.fullmatch(r'[A-Za-z\u2220\[]*\d[\w\u00d7.\-]*', v):  # designations
        return False
    if re.search(r'\.(rs|json|saproject|png|bmp|md|ttf|otf|glsl)\b', v) and ' ' not in v:
        return False
    if v.startswith('#version') or 'gl_' in v or 'uniform ' in v:
        return False
    return True

def main():
    plain = collections.OrderedDict()
    fmt = collections.OrderedDict()
    for f in files():
        src = open(f, encoding='utf-8').read()
        ts = test_start(src)
        rel = os.path.relpath(f, ROOT)
        for st, en, v, ctx, raw in scan(src):
            if st >= ts or raw:
                continue
            name = ctx[0]
            if name in SKIP_CTX or name.split('::')[-1] in SKIP_CTX:
                continue
            if not is_candidate(v):
                continue
            line = src.count('\n', 0, st) + 1
            if name in ('format!',) and ctx[1] == 0 and re.search(r'\{[^}]*\}', v):
                fmt.setdefault(v, []).append(f'{rel}:{line}')
            else:
                plain.setdefault(v, []).append(f'{rel}:{line}:{name}')
    json.dump({'plain': plain, 'fmt': fmt}, open(os.path.join(os.path.dirname(__file__), 'candidates.json'), 'w'),
              ensure_ascii=False, indent=0)
    print(len(plain), 'plain', len(fmt), 'fmt', sum(len(k) for k in plain) + sum(len(k) for k in fmt), 'chars')

main()
