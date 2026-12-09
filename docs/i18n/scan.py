#!/usr/bin/env python3
"""Scan Rust sources for string literals with their call context.

Yields (file, start, end, value, ctx) where ctx is the identifier of the
innermost call/macro whose argument list directly contains the literal
(e.g. 'label', 'button', 'new', 'format!') and argpos (0-based index),
plus the preceding path segment (e.g. 'RichText::new').
"""
import re, sys, json, os

def scan(src):
    i, n = 0, len(src)
    stack = []  # entries: dict(name, argpos, open_char)
    out = []
    in_test_depth = None
    while i < n:
        c = src[i]
        # comments
        if src.startswith('//', i):
            j = src.find('\n', i)
            i = n if j < 0 else j
            continue
        if src.startswith('/*', i):
            depth = 1; i += 2
            while i < n and depth:
                if src.startswith('/*', i): depth += 1; i += 2
                elif src.startswith('*/', i): depth -= 1; i += 2
                else: i += 1
            continue
        # raw strings
        m = re.match(r'b?r(#*)"', src[i:i+10])
        if m and (i == 0 or not (src[i-1].isalnum() or src[i-1] == '_')):
            hashes = m.group(1)
            start = i
            j = i + len(m.group(0))
            endtok = '"' + hashes
            k = src.find(endtok, j)
            val = src[j:k]
            out.append((start, k + len(endtok), val, ctx_of(stack), True))
            i = k + len(endtok)
            continue
        if c == '"' or (c == 'b' and i + 1 < n and src[i+1] == '"' and not (src[i-1].isalnum() or src[i-1]=='_')):
            start = i
            j = i + (2 if c == 'b' else 1)
            buf = []
            while src[j] != '"':
                if src[j] == '\\':
                    buf.append(src[j:j+2]); j += 2
                else:
                    buf.append(src[j]); j += 1
            val = ''.join(buf)
            out.append((start, j + 1, val, ctx_of(stack), c == 'b'))
            i = j + 1
            continue
        if c == "'":
            # char literal or lifetime
            m = re.match(r"'(\\.|\\u\{[0-9a-fA-F]+\}|\\x[0-9a-fA-F]{2}|[^\\'])'", src[i:i+12])
            if m:
                i += len(m.group(0)); continue
            i += 1; continue
        if c in '([{':
            # find callee name before '('
            name = ''
            if c == '(':
                k = i - 1
                while k >= 0 and src[k] in ' \t\n': k -= 1
                if k >= 0 and src[k] == '!':
                    k2 = k - 1
                    e = k2 + 1
                    while k2 >= 0 and (src[k2].isalnum() or src[k2] == '_'): k2 -= 1
                    name = src[k2+1:e] + '!'
                else:
                    # skip generic turbofish ::<..>
                    e = k + 1
                    while k >= 0 and (src[k].isalnum() or src[k] in '_:'): k -= 1
                    name = src[k+1:e]
            stack.append({'name': name, 'arg': 0, 'open': c})
            i += 1; continue
        if c in ')]}':
            if stack: stack.pop()
            i += 1; continue
        if c == ',':
            if stack: stack[-1]['arg'] += 1
            i += 1; continue
        i += 1
    return out

def ctx_of(stack):
    if not stack: return ('', 0, '')
    top = stack[-1]
    outer = stack[-2]['name'] if len(stack) > 1 else ''
    return (top['name'] if top['open'] == '(' else top['open'], top['arg'], outer)

if __name__ == '__main__':
    for f in sys.argv[1:]:
        s = open(f, encoding='utf-8').read()
        for st, en, v, ctx, raw in scan(s):
            line = s.count('\n', 0, st) + 1
            print(json.dumps([f, line, ctx[0], ctx[1], ctx[2], v], ensure_ascii=False))
