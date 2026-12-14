"""Turn viewtest.lua's .cells dumps into PNGs (needs Pillow).  python -I viewpng.py <dir>"""
import os, sys
from PIL import Image, ImageDraw, ImageFont
PAL = {'0': (240, 240, 240), '1': (242, 178, 51), '2': (229, 127, 216), '3': (153, 178, 242), '4': (222, 222, 108),
       '5': (127, 204, 25), '6': (242, 178, 204), '7': (76, 76, 76), '8': (153, 153, 153), '9': (76, 153, 178),
       'a': (178, 102, 229), 'b': (51, 102, 204), 'c': (127, 102, 76), 'd': (87, 166, 78), 'e': (204, 76, 76), 'f': (17, 17, 17)}
CW, CH = 12, 18
font = ImageFont.load_default(size=15)
d = sys.argv[1]
for fn in sorted(os.listdir(d)):
    if not fn.endswith('.cells'): continue
    rows = [l.split(' ') for l in open(os.path.join(d, fn)).read().splitlines()]
    w, h = len(rows[0][1]), len(rows)
    im = Image.new('RGB', (w * CW, h * CH))
    dr = ImageDraw.Draw(im)
    for y, (chs, fg, bg) in enumerate(rows):
        for x in range(w):
            ch = int(chs[2 * x:2 * x + 2], 16)
            f, b = PAL[fg[x]], PAL[bg[x]]
            x0, y0 = x * CW, y * CH
            dr.rectangle([x0, y0, x0 + CW - 1, y0 + CH - 1], fill=b)
            if 128 <= ch < 160:
                v = ch - 128
                for i in range(5):
                    if v >> i & 1:
                        px, py = i % 2, i // 2
                        dr.rectangle([x0 + px * 6, y0 + py * 6, x0 + px * 6 + 5, y0 + py * 6 + 5], fill=f)
            elif ch != 32:
                dr.text((x0 + 1, y0), chr(ch), fill=f, font=font)
    im.save(os.path.join(d, fn[:-6] + '.png'))
    print(fn[:-6] + '.png')
