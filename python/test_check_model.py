import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from usv_simulator.fmu_runner import UsvFmuRunner as Runner


class MetadataTest(unittest.TestCase):
    @patch("usv_simulator.fmu_runner.read_model_description")
    def test_contract(self, read):
        names = Runner.CONTROL_NAMES + Runner.INITIAL_NAMES + Runner.OUTPUT_NAMES
        variables = [SimpleNamespace(name=n, valueReference=i, type="Real")
                     for i, n in enumerate(names)]
        read.return_value = SimpleNamespace(fmiVersion="2.0", coSimulation=object(),
                                            modelVariables=variables)
        path = Path(__file__)
        self.assertEqual(len(Runner.inspect_model(path)[1]), 18)
        variables[-1].type = "Integer"
        with self.assertRaisesRegex(RuntimeError, "Expected Real"):
            Runner.inspect_model(path)
        variables.pop()
        with self.assertRaisesRegex(RuntimeError, "missing"):
            Runner.inspect_model(path)
        read.return_value.coSimulation = None
        with self.assertRaisesRegex(RuntimeError, "Co-Simulation"):
            Runner.inspect_model(path)
