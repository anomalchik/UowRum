"""Run with python tests/relief_profile.py (requires NumPy)."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/"tools"))
from relief_profile import measure


class ProfileTest(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(831)
        self.x, self.y = rng.uniform(-10,10,3600), rng.uniform(0,240,3600)
        self.z = 4+.003*self.x+.00002*self.y**2+.0001*self.x*self.y

    def test_known_wave(self):
        z = self.z-.006*np.cos(2*np.pi*(self.y/20-.21))
        z[::27] += .1
        result = measure(np.c_[self.x,self.y,z],20,0,12)
        self.assertAlmostEqual(result["amplitude"],.006,delta=.0001)
        self.assertAlmostEqual(result["phase_cycles"],.21,delta=.002)
        self.assertGreater(result["coherence"],.99)

    def test_no_wave(self):
        result = measure(np.c_[self.x,self.y,self.z],20,0,12)
        self.assertLess(result["amplitude"],1e-12)
        self.assertIsNone(result["phase_cycles"])

    def test_missing(self):
        with self.assertRaises(ValueError):
            measure(np.c_[self.x,self.y%20,self.z],20,0,12)

    def test_opposite_phases(self):
        z = self.z-.006*np.cos(2*np.pi*self.y/20)*(-1)**(self.y//40)
        self.assertLess(measure(np.c_[self.x,self.y,z],20,0,12)["coherence"],.01)


if __name__ == "__main__":
    unittest.main()
