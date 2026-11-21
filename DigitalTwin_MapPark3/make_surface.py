"""surface.png for DigitalTwin_MapPark3 (1 px = 1 mm, image centre = world origin, +Y up).
Two square boxes of 25 mm black tape on white, sizes as measured by hand by J (inner 141 and 184.6 mm):
  14 cm box centred at (0, -350), 18 cm box centred at (0, +350). The car starts at negative X and drives towards +X,
  so each box's ENTRY edge is its left (-X) side; the car's left is +Y.
"""
from PIL import Image, ImageDraw
W = H = 1400
TAPE = 25.0
BOXES = [(141.0, 0.0, -350.0), (184.6, 0.0, 350.0)]
im = Image.new('L', (W, H), 255)
d = ImageDraw.Draw(im)
px = lambda X, Y: (W / 2 + X, H / 2 - Y)
for inner, cx, cy in BOXES:
    o = inner / 2 + TAPE; i = inner / 2
    d.rectangle([px(cx - o, cy + o), px(cx + o, cy - o)], fill=0)
    d.rectangle([px(cx - i, cy + i), px(cx + i, cy - i)], fill=255)
im.convert('RGB').save('surface.png')
print('surface.png', im.size)
