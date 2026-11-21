"""Draws surface.png for DigitalTwin_Park (1 px = 1 mm, image centre = world origin, world y up).

Box frame, not the field map: every real trial starts square to the chosen box, about 20 cm before its
entry edge, so only the box size matters. Three boxes (inner 95, 140, 180 mm; tape 25 mm, J 11-13) in
separate lanes at world y = +300, 0, -300. Each box's entry tape OUTER edge is at world x = 0 and the
car drives in +x. Field-map positions/angles are in notes/field_map_20261117.md.
"""
from PIL import Image, ImageDraw
W, H, TAPE = 1300, 900, 25
LANES = {95: 300, 140: 0, 180: -300}
im = Image.new('L', (W, H), 255)
d = ImageDraw.Draw(im)
px = lambda x: W / 2 + x
py = lambda y: H / 2 - y
for inner, yc in LANES.items():
    half = inner / 2 + TAPE
    d.rectangle([px(0), py(yc + half), px(inner + 2 * TAPE) - 1, py(yc - half) - 1], fill=0)
    d.rectangle([px(TAPE), py(yc + inner / 2), px(TAPE + inner) - 1, py(yc - inner / 2) - 1], fill=255)
im.convert('RGB').save('surface.png')
print('surface.png', im.size)
