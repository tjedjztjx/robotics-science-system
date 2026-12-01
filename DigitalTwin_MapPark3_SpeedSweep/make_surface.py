"""surface.png for DigitalTwin_MapPark3: the real lab field (6 A3 sheets, J 11-17, unchanged on 11-21), 1 px = 1 mm.
Same frame as DigitalTwin_ParkNav/make_field.py: X = -x_map (to the right in J's photo), Y = y_map (up), field
X in [-840, 0], Y in [0, 891]. A 400 mm margin of table (very light grey, reads as white) is added on every side so
starts outside the sheets can be drawn; the image centre stays at (-420, 445.5) = SURFACE_OFFSET_X/Y_MM.
Boxes: 25 mm tape, inner size as measured (14 cm box 141 mm, 18 cm box 184.6 mm, 9.5 cm box 95.5 mm),
rotation = angle of the box edges from +X (lower edge rises to the right in the photo = positive).
"""
import math
from PIL import Image, ImageDraw
M = 400
W, H = 840 + 2 * M, 891 + 2 * M
CX, CY = -420.0, 445.5
TAPE = 25
BOXES = [(141.0, -640, 156, 0.0), (95.5, -651.2, 737.1, 30.7), (184.6, -200, 438, 23.4)]
im = Image.new('L', (W, H), 235)
d = ImageDraw.Draw(im)
def to_px(X, Y):
    return (W / 2 + (X - CX), H / 2 - (Y - CY))
d.rectangle([to_px(-840, 891), to_px(0, 0)], fill=255)
for col in range(1, 2):
    x0, _ = to_px(-420, 0); d.line([(x0, to_px(0, 891)[1]), (x0, to_px(0, 0)[1])], fill=225)
for row in (297, 594):
    _, y0 = to_px(0, row); d.line([(to_px(-840, 0)[0], y0), (to_px(0, 0)[0], y0)], fill=225)
def square(cx, cy, half, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    pts = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return [to_px(cx + c * u - s * v, cy + s * u + c * v) for u, v in pts]
for inner, cx, cy, deg in BOXES:
    d.polygon(square(cx, cy, inner / 2 + TAPE, deg), fill=0)
    d.polygon(square(cx, cy, inner / 2, deg), fill=255)
im.convert('RGB').save('surface.png')
print('surface.png', im.size)
