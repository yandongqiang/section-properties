#!/usr/bin/env python3
"""Build the bundled CJK fallback font subset.

usage: SRC_FONT=/path/NotoSansSC-Regular.otf make_font.py <extra-text-files...>
(the full font is not in the repo: notofonts/noto-cjk Sans/SubsetOTF/SC)
Coverage = ASCII + Latin-1 + Greek + general punctuation / math / arrows /
box symbols + CJK punctuation + full-width forms + all GB2312 characters +
every character appearing in the given files (translations, sources)."""
import sys, os, subprocess
HERE = os.path.dirname(os.path.abspath(__file__))
chars = set()
for b1 in range(0xA1, 0xF8):
    for b2 in range(0xA1, 0xFF):
        try:
            chars.add(bytes([b1, b2]).decode('gb2312'))
        except UnicodeDecodeError:
            pass
for lo, hi in [(0x20, 0x7E), (0xA0, 0xFF), (0x370, 0x3FF), (0x2000, 0x206F), (0x2070, 0x209F),
               (0x2100, 0x214F), (0x2150, 0x218F), (0x2190, 0x21FF), (0x2200, 0x22FF), (0x2300, 0x23FF),
               (0x2460, 0x24FF), (0x2500, 0x257F), (0x25A0, 0x25FF), (0x2600, 0x26FF), (0x3000, 0x303F),
               (0xFF00, 0xFFEF)]:
    chars.update(chr(c) for c in range(lo, hi + 1))
for f in sys.argv[1:]:
    chars.update(open(f, encoding='utf-8', errors='ignore').read())
chars = {c for c in chars if ord(c) >= 0x20}
ASSETS = os.path.join(HERE, '..', '..', 'apps', 'viewport-poc', 'assets', 'fonts')
txt = os.path.join(HERE, 'chars.txt')
open(txt, 'w', encoding='utf-8').write(''.join(sorted(chars)))
out = os.path.join(ASSETS, 'NotoSansSC-Subset.otf')
subprocess.check_call([sys.executable, '-m', 'fontTools.subset', os.environ['SRC_FONT'],
                       f'--text-file={txt}', f'--output-file={out}', '--no-hinting',
                       '--layout-features=', '--desubroutinize', '--name-IDs=*', '--name-languages=*',
                       '--drop-tables+=GSUB,GPOS,GDEF,BASE,VORG,vhea,vmtx,DSIG'])
print(len(chars), 'chars ->', os.path.getsize(out), 'bytes')
