"""End-to-end regressions for supported floor completion and obstacle retention."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import numpy as np


class GroundConversionTest(unittest.TestCase):
    def test_floor_completion_preserves_objects_and_unobserved_cells(self):
        converter = os.environ.get("PCD_TERRAIN_CONVERTER")
        if not converter:
            self.skipTest("PCD_TERRAIN_CONVERTER is required")
        points = []
        for i in range(45):
            for j in range(45):
                if 30 <= i <= 32 and 30 <= j <= 32:
                    continue
                x, y = (i + .5) * .1, (j + .5) * .1
                missing_floor = 18 <= i <= 20 and 18 <= j <= 20
                box = 10 <= i <= 12 and 10 <= j <= 12
                if not missing_floor:
                    points.extend([(x, y, .22 if box else 0.)] * 20)
                ceiling = 1.2 if 30 <= i <= 32 and 10 <= j <= 12 else 3.2
                points.extend([(x, y, ceiling)] * 200)
                if 35 <= i <= 40 and 10 <= j <= 15:
                    points.extend([(x, y, .8)] * 80)
        points = np.asarray(points, dtype="<f4")
        outputs = []
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            for number, cloud in enumerate([points, points[::-1]]):
                pcd = folder / f"input_{number}.pcd"
                with pcd.open("wb") as stream:
                    stream.write((
                        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                        f"COUNT 1 1 1\nWIDTH {len(cloud)}\nHEIGHT 1\n"
                        f"POINTS {len(cloud)}\nDATA binary\n").encode())
                    cloud.tofile(stream)
                npz = folder / f"terrain_{number}.npz"
                subprocess.run(
                    [converter, str(pcd), str(npz), str(folder / f"map_{number}.yaml"),
                     "--required-clearance-m=1.70"], check=True, capture_output=True, text=True)
                with np.load(npz) as data:
                    outputs.append({key: np.array(data[key]) for key in data.files})
            np.testing.assert_array_equal(outputs[0]["class"], outputs[1]["class"])
            np.testing.assert_allclose(
                outputs[0]["elevation_min"], outputs[1]["elevation_min"],
                atol=1e-6, rtol=0, equal_nan=True)
            data = outputs[0]
            metadata = json.loads(bytes(data["meta"]).decode())
            upper = np.asarray(metadata["position"]) + (
                np.asarray(metadata["size"]) * metadata["resolution"] / 2)

            def index(i, j):
                xy = np.asarray([(i + .5) * .1, (j + .5) * .1])
                return tuple(np.floor((upper - xy) / metadata["resolution"]).astype(int))

            self.assertEqual(data["class"][index(19, 19)], 1)
            self.assertEqual(data["ground_inferred"][index(19, 19)], 1)
            self.assertEqual(data["class"][index(11, 11)], 2)
            self.assertEqual(data["class"][index(31, 11)], 2)
            self.assertEqual(data["class"][index(37, 12)], 2)
            self.assertEqual(data["class"][index(31, 31)], 0)
            self.assertFalse(np.any((data["n_points"] == 0) & (data["class"] == 1)))


if __name__ == "__main__":
    unittest.main()
