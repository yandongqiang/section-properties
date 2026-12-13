#!/usr/bin/env python3
"""Validate a translation output file against its chunk.
usage: check.py chunkN.jsonl outN.jsonl"""
import json, re, sys
PH = re.compile(r'\{\{|\}\}|\{[^{}]*\}')
src = {}
for l in open(sys.argv[1]):
    d = json.loads(l); src[d['id']] = d
out = {}
bad = 0
for n, l in enumerate(open(sys.argv[2])):
    l = l.strip()
    if not l: continue
    try:
        d = json.loads(l)
    except Exception as e:
        print('line', n + 1, 'bad json', e); bad += 1; continue
    i = d.get('id')
    if i not in src: print('unknown id', i); bad += 1; continue
    zh = d.get('zh')
    if not isinstance(zh, str) or not zh: print('id', i, 'missing zh'); bad += 1; continue
    out[i] = zh
    if zh == '=': continue
    a = PH.findall(src[i]['text']); b = PH.findall(zh)
    if a != b:
        print('id', i, 'placeholder mismatch', a, b); bad += 1
missing = [i for i in src if i not in out]
print(f'{len(out)}/{len(src)} translated, {len(missing)} missing, {bad} problems')
if missing: print('missing ids:', missing[:50])
