from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from verify_enclosure import EnclosureTest, ROOT


class IOFaceTest(unittest.TestCase):
    def test_six_ports_and_wall_ligaments(self):
        has = EnclosureTest().mesh('Base_v2', 29)
        # Probe in the connector wall plane; dimensions in the PCB datum.
        y = 66.3
        for x,z in ((7,10.3),(22.02,15.6),(40.11,15.6),(57.81,16.8),(72.34,17.6),(83.72,11.0)):
            self.assertFalse(has(x,y,z), (x,z))
            self.assertFalse(has(x,y,z+.2), (x,z))
        for x,z in ((13.0,10.2),(31.1,15.6),(49.1,17),(66.9,17),(77.8,12),
                    (45,4.5),(50,28),(72.34,28),(22,23.4),(57.81,7.8),(7,13.2),(83.72,15.3)):
            self.assertTrue(has(x,y,z), (x,z))
        for x,z in ((22.02,9),(22.02,22.8),(40.11,22.8),(57.81,25.2),
                    (72.34,26.3),(72.34,8.9),(7,8),(83.72,7.2)):
            self.assertFalse(has(x,y,z), (x,z))
        self.assertFalse(has(31.1,64.97,15.6), 'connector envelope clearance')
        self.assertFalse(has(31.1,67.6,15.6), 'external setback')
        self.assertFalse(has(-8,16,9), 'side switch relief')
        self.assertFalse(has(97,19,9), 'microSD relief')
        self.assertFalse(has(75,-6,9), 'front relief')
        for x,z in ((3,3),(87,3),(3,47),(87,47)):
            self.assertTrue(has(x+2.2,z,7.45))
            self.assertFalse(has(x,z,6.0))
        for x in (-4.6,94.6):
            for y in (-2,64):
                self.assertFalse(has(x,y,24))
                self.assertTrue(has(x,y+2,24))


if __name__ == '__main__':
    unittest.main()
