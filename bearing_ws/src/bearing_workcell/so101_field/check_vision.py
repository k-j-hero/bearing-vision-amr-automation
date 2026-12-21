import unittest

from offsets import ROOT, cv, measure, np, ref


class Vision(unittest.TestCase):
    def test_identity(self):
        self.assertTrue(all(np.linalg.norm(v) < 1.0e-6 for v in measure(ref).values()))

    def test_second_photo(self):
        delta = measure(cv.imread(str(ROOT / "data/check.jpg"), 0))
        self.assertTrue(0.20 < np.linalg.norm(delta["pick_relative"]) < 0.42)
        for k in ["A", "B", "pick"]:
            np.testing.assert_allclose(
                np.subtract(delta[k], delta["base"]), delta[k + "_relative"], atol=0.00002
            )

    def test_no_frame(self):
        for f in (None, np.zeros((360, 640), np.uint8), np.zeros_like(ref)):
            with self.assertRaises(ValueError):
                measure(f)

    def test_bearing_occluded(self):
        test_frame = ref.copy()
        test_frame[465:553, 948:1035] = 128
        with self.assertRaises(ValueError):
            measure(test_frame)


if __name__ == "__main__":
    unittest.main()
