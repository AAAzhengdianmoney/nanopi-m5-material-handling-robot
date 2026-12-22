from collections import Counter
from math import isclose
from pathlib import Path
import struct
import unittest

ROOT = Path(__file__).parent


def read_stl(path):
    data = path.read_bytes()
    if len(data) >= 84 and len(data) == 84 + 50 * struct.unpack_from('<I', data, 80)[0]:
        coords = [q[3:12] for q in struct.iter_unpack('<12fH', data[84:])]
        return [[tuple(q[i:i+3]) for i in (0, 3, 6)] for q in coords]
    vertices = [tuple(map(float,line.split()[1:])) for line in data.decode('ascii').splitlines() if line.lstrip().startswith('vertex ')]
    return [vertices[i:i+3] for i in range(0, len(vertices), 3)]


def contains(triangles, xyz):
    x, y, z = xyz
    levels = set()
    for (ax,ay,az),(bx,by,bz),(cx,cy,cz) in triangles:
        d = (by-cy)*(ax-cx)+(cx-bx)*(ay-cy)
        if abs(d) < 1e-9:
            continue
        u = ((by-cy)*(x-cx)+(cx-bx)*(y-cy))/d
        v = ((cy-ay)*(x-cx)+(ax-cx)*(y-cy))/d
        w = 1-u-v
        if min(u,v,w) >= -1e-8:
            levels.add(round(u*az+v*bz+w*cz,5))
    return sum(q > z+1e-5 for q in levels) % 2 == 1


class EnclosureTest(unittest.TestCase):
    def mesh(self, part, height):
        native = ROOT / f'NanoPi_M5_2411_{part}.SLDPRT'
        stl = native.with_suffix('.stl')
        self.assertTrue(native.is_file(), f'Missing SolidWorks {part}')
        self.assertTrue(stl.is_file(), f'Missing printable {part}')
        m = read_stl(stl)
        self.assertGreater(len(m), 50)
        points = set(p for t in m for p in t)
        mins = [min(p[i] for p in points) for i in range(3)]
        maxs = [max(p[i] for p in points) for i in range(3)]
        self.assertTrue(all(isclose(b-a,e,abs_tol=.02) for a,b,e in zip(mins,maxs,(108,76,height))), (mins,maxs))
        # SolidWorks may export shared vertices with tiny floating-point differences.
        welded = [tuple(tuple(round(v, 5) for v in p) for p in t) for t in m]
        self.assertTrue(all(len(set(t)) == 3 for t in welded), f'{part}: degenerate triangle')
        edges = Counter(tuple(sorted((a,b))) for t in welded for a,b in zip(t,(t[1],t[2],t[0])))
        self.assertTrue(all(n==2 for n in edges.values()), f'{part}: non-manifold edge')
        # Positive-coordinate STL shifts do not affect the layout checks.
        shift = tuple(a-b for a,b in zip(mins,(-9,-7,0)))
        return lambda x,y,z: contains(m,(x+shift[0],y+shift[1],z+shift[2]))

    def test_base(self):
        has = self.mesh('Base',29)
        for x,y in ((3,3),(87,3),(3,47),(87,47)):
            self.assertTrue(has(x,y,1.25))
            self.assertFalse(has(x,y,6.0))
            self.assertTrue(has(x+2.2,y,7.45))
            self.assertFalse(has(x+2.2,y,7.55))
        for x in (-4.6,94.6):
            for y in (-2,64):
                self.assertFalse(has(x,y,24))
                self.assertTrue(has(x,y+2.0,24))
        for x in (6,22,40,58,72,84):
            self.assertFalse(has(x,68,14), f'Blocked rear port at {x}')
        self.assertFalse(has(97,19,9), 'microSD access blocked')
        self.assertFalse(has(-8,16,9), 'side button access blocked')
        self.assertFalse(has(75,-6,9), 'front access blocked')
        self.assertTrue(has(45,30,1.25))
        self.assertFalse(has(45,30,2.55))

    def test_lid(self):
        has = self.mesh('Lid',2.4)
        for x in (-4.6,94.6):
            for y in (-2,64):
                self.assertFalse(has(x,y,1.2))
                self.assertTrue(has(x+2.0,y,1.2))
        for y in range(13,50,6):
            self.assertFalse(has(25,y,1.2))
            self.assertFalse(has(60,y,1.2))
            self.assertTrue(has(25,y+3,1.2))
        self.assertTrue(has(45,31,1.2))


if __name__ == '__main__':
    unittest.main()
