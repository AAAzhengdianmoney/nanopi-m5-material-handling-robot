import unittest
from verify_enclosure import EnclosureTest as MeshCheck


class V3Test(unittest.TestCase):
    def setUp(self):
        self.inside = MeshCheck().mesh('Base_v3', 29)

    def test_ribbon_and_button_side(self):
        inside = self.inside
        for x in (15.52, 51.23):
            for y in (-6.9, -5.6, -4.5, -3, 1):
                for dx in (-8.2, 0, 8.2):
                    for z in (5.25, 7.05):
                        self.assertFalse(inside(x+dx, y, z), (x+dx, y, z))
            for dx, z in ((-8.6,6.15),(8.6,6.15),(0,4.95),(0,7.35)):
                self.assertTrue(inside(x+dx,-5.6,z), (x+dx,z))
        for x in (70.39, 80.39):
            for y in (-6.9, -5.6, -4.5, -3):
                self.assertFalse(inside(x,y,10.45), (x,y))
            self.assertTrue(inside(x,-5.6,12.3))
        for x,z in ((33.38,6.15),(63,6.15),(75,9),(85,16),(40,15)):
            self.assertTrue(inside(x,-5.6,z), (x,z))

    def test_card_side_and_closed_other_side(self):
        inside = self.inside
        for x in (90.5, 95.2, 96.5, 98.8):
            for y in (12.05,18.5,24.95):
                self.assertFalse(inside(x,y,10.4), (x,y))
        # Recess brings the outer slot face close to the card socket.
        self.assertTrue(inside(91.5,18.5,13.5))
        self.assertFalse(inside(92.4,18.5,13.5))
        for y,z in ((18.5,13.5),(11.15,10.4),(25.85,10.4)):
            self.assertTrue(inside(91.5,y,z), (y,z))
            self.assertFalse(inside(98,y,z), (y,z))
        for p in ((98,18.5,14.5),(98,10,10.4),(97,35,9),(-8,16,9),(-8,29,10),(-8,40,15)):
            self.assertTrue(inside(*p), p)

    def test_main_ports_and_mounts(self):
        inside = self.inside
        for x,z in ((7,10.3),(22.02,15.6),(40.11,15.6),(57.81,16.8),(72.34,17.6),(83.72,11)):
            self.assertFalse(inside(x,66.3,z), (x,z))
        for x,z in ((13,10.2),(31.1,15.6),(49.1,17),(66.9,17),(77.8,12),(50,28)):
            self.assertTrue(inside(x,66.3,z), (x,z))
        for x,y in ((3,3),(87,3),(87,47),(3,47)):
            self.assertFalse(inside(x,y,6))
            self.assertTrue(inside(x+2.2,y,7.45))
            self.assertFalse(inside(x+2.2,y,7.55))
        for x in (-4.6,94.6):
            for y in (-2,64):
                self.assertFalse(inside(x,y,24))
                self.assertTrue(inside(x,y+2,24))
        self.assertTrue(inside(45,30,2.45))
        self.assertFalse(inside(45,30,2.55))
