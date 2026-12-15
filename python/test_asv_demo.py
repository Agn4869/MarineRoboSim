import tempfile
from pathlib import Path
import unittest

from asv_demo import COLUMNS, read_track


class TrackTest(unittest.TestCase):
    def test_contract(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "track.csv"
            first = COLUMNS + "\n0,0,0,0,0,0,0\n"
            path.write_text(first + "1,2,3,4,5,6,7\n")
            self.assertEqual(read_track(path).shape, (2, 7))
            for bad in ("", "0,2,3,4,5,6,7", "1,2,3,nan,5,6,7", "1,2,3"):
                path.write_text(first + bad)
                with self.assertRaises(ValueError):
                    read_track(path)
            path.write_text(first.replace("time_s", "time_ms") + "1,2,3,4,5,6,7")
            with self.assertRaises(ValueError):
                read_track(path)
