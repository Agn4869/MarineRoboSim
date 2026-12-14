"""Offline checks. PVS integration runs when its source is on PYTHONPATH."""
import importlib.util
import math
import posixpath
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
from zipfile import ZipFile

import numpy as np

from usv_demo import USVDemo


class DemoTest(unittest.TestCase):
    def test_static_and_straight(self):
        boat = USVDemo()
        before = boat.nu.copy()
        nu, _ = boat.dynamics(None, boat.nu, boat.u_actual, np.zeros(4), .05)
        np.testing.assert_array_equal(nu, before)
        for _ in range(150):
            nu, _ = boat.dynamics(None, nu, boat.u_actual, [0, 60, 0, 0], .05)
        self.assertGreater(nu[0], 0)
        np.testing.assert_array_equal(nu[1:], before[1:])
        np.testing.assert_array_equal(boat.nu, before)

    def test_rudder_pulse_and_bucket(self):
        boat = USVDemo()
        def step(inputs):
            return boat.dynamics(None, boat.nu, boat.u_actual, inputs, .05)[0]
        self.assertGreater(step([30, 60, 0, 0])[5], 0)
        self.assertAlmostEqual(step([30, 60, 0, 0])[5], -step([-30, 60, 0, 0])[5])
        self.assertLess(step([0, 0, 0, -50])[5], 0)
        self.assertLess(step([0, 60, 100, 0])[0], 0)

    def test_limits(self):
        boat = USVDemo()
        _, actual = boat.dynamics(None, boat.nu, boat.u_actual, [160, -80, 170, -120], .05)
        np.testing.assert_array_equal(actual, [100, 0, 100, -100])
        for dt in (math.nan, 0., -1.):
            with self.assertRaises(ValueError):
                boat.dynamics(None, boat.nu, boat.u_actual, [0]*4, dt)

    @unittest.skipUnless(importlib.util.find_spec('python_vehicle_simulator'), 'PVS source required')
    def test_official_loop(self):
        from python_vehicle_simulator.lib import simulate
        t, data = simulate(1200, .05, USVDemo())
        self.assertEqual(data.shape, (1201, 20))
        self.assertTrue(np.isfinite(data).all())
        self.assertAlmostEqual(float(t[-1, 0]), 60)
        self.assertGreater(data[500, 11], 0)
        self.assertLess(data[690, 11], 0)
        self.assertLess(data[990, 6], data[870, 6])
        np.testing.assert_allclose(data[1:, 16:20], data[:-1, 12:16])

    def test_slx_package(self):
        model = Path(__file__).resolve().parents[1] / 'simulink' / 'mrs_demo.slx'
        with ZipFile(model) as archive:
            self.assertIsNone(archive.testzip())
            for entry in archive.namelist():
                self.assertTrue(entry.endswith(('.xml', '.rels')))
                tree = ET.fromstring(archive.read(entry))
                if entry.endswith('.rels'):
                    base = posixpath.dirname(posixpath.dirname(entry))
                    for link in tree:
                        target = posixpath.join(base, link.attrib['Target'])
                        self.assertIn(posixpath.normpath(target).lstrip('/'), archive.namelist())
            diagram = ET.fromstring(archive.read('simulink/systems/system_root.xml'))
            for kind, count in [('Inport', 8), ('Outport', 11), ('Integrator', 6)]:
                self.assertEqual(len(diagram.findall(f"Block[@BlockType='{kind}']")), count)
            ids = {b.get('SID') for b in diagram.findall('Block')}
            for p in diagram.iter('P'):
                if p.get('Name') in ('Src', 'Dst'):
                    self.assertIn(p.text.split('#')[0], ids)
            self.assertEqual(sum('stateflow/chart_' in n for n in archive.namelist()), 6)
