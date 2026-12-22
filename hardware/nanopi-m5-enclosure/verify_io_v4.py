import sys
import unittest
import verify_enclosure


class V4Test(unittest.TestCase):
    def test_three_separate_ribbon_exits(self):
        inside = verify_enclosure.EnclosureTest().mesh(part, 29)
        for y in (-6.9, -5.7, -4.5):
            for x in (15.52, 33.376, 51.23):
                for dx in (-8.3, 0, 8.3):
                    for z in (5.2, 6.15, 7.1):
                        self.assertFalse(inside(x+dx, y, z), (x+dx, y, z))
                for z in (5.0, 7.3):
                    self.assertTrue(inside(x, y, z), (x, y, z))
            for x in (24.45, 42.30):
                for z in (5.2, 6.15, 7.1):
                    self.assertTrue(inside(x, y, z), (x, y, z))


part = 'Base_v4'
if __name__ == '__main__':
    if len(sys.argv) > 1:
        part = sys.argv.pop(1)
    unittest.main()
