"""surface.png for DigitalTwin_ParkNav: the real 6-sheet field (J, 11-17), 1 px = 1 mm.
Field frame X = -x_map, Y = y_map (mm); X in [-840, 0], Y in [0, 891]. Image centre = (-420, 445.5),
so SURFACE_OFFSET_X_MM = -420, SURFACE_OFFSET_Y_MM = 445.5. Boxes (inner, tape 25 mm), rotation = angle
of the box edges from +X (lower edge rises to the right in J's photo = positive):
  14 cm (-640, 156) 0 deg; 9.5 cm (-651.2, 737.1) 30.7 deg; 18 cm (-200, 438) 23.4 deg.
"""
import math
from PIL import Image, ImageDraw
W, H = 840, 891
CX, CY = -420.0, 445.5
TAPE = 25
BOXES = [(140, -640, 156, 0.0), (95, -651.2, 737.1, 30.7), (180, -200, 438, 23.4)]
im = Image.new('L', (W, H), 255)
d = ImageDraw.Draw(im)
def to_px(X, Y):
    return (W / 2 + (X - CX), H / 2 - (Y - CY))
def square(cx, cy, half, deg):
    a = math.radians(deg); c, s = math.cos(a), math.sin(a)
    pts = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return [to_px(cx + c * u - s * v, cy + s * u + c * v) for u, v in pts]
for inner, cx, cy, deg in BOXES:
    d.polygon(square(cx, cy, inner / 2 + TAPE, deg), fill=0)
    d.polygon(square(cx, cy, inner / 2, deg), fill=255)
im.convert('RGB').save('surface.png')
print('surface.png', im.size)
