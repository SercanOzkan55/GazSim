#!/usr/bin/env python3
"""Report where the three cubes really are in Gazebo and whether each is fully inside its zone.

Reads one /world/competition_arena/pose/info message with the gz CLI (ground truth, not the
robot's estimate). A cube counts when its center is within 0.21 m of the zone center on both
axes (0.30 m zone half-size - 0.09 m cube half-size).
"""

import re
import subprocess
import sys

ZONES = {'red': (2.35, 1.20), 'green': (2.35, 0.00), 'blue': (2.35, -1.20)}
LIMIT = 0.30 - 0.09

text = subprocess.run(
    ['gz', 'topic', '-e', '-n', '1', '-t', '/world/competition_arena/pose/info'],
    capture_output=True, text=True, timeout=60,
).stdout

delivered = 0
for color, (zx, zy) in ZONES.items():
    m = re.search(
        r'name: "%s_cube".*?position \{(.*?)\}' % color, text, re.S
    )
    if not m:
        print(f'{color:5s}: pose not found')
        continue
    pos = dict(re.findall(r'([xyz]): (-?[\d.e+-]+)', m.group(1)))
    x, y = float(pos.get('x', 0.0)), float(pos.get('y', 0.0))
    inside = abs(x - zx) <= LIMIT and abs(y - zy) <= LIMIT
    delivered += inside
    print(f'{color:5s}: ({x:+.3f}, {y:+.3f})  offset from zone center '
          f'({x - zx:+.3f}, {y - zy:+.3f})  {"IN ZONE" if inside else "NOT in zone"}')
print(f'Delivered (ground truth): {delivered}/3')
sys.exit(0)
