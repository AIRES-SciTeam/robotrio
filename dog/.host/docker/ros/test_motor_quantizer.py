import unittest

from motor_quantizer import MotorQuantizer


class MotorQuantizerTest(unittest.TestCase):
    def test_stationary_boundary_noise_does_not_toggle(self):
        quantizer = MotorQuantizer()
        outputs = []
        for sample in (52.35, 52.98, 52.35, 52.98):
            output = quantizer.preview({"12": sample})
            quantizer.commit(output)
            outputs.append(output["12"])
        self.assertEqual(outputs, [52, 53, 53, 53])

    def test_real_motion_crosses_hysteresis(self):
        quantizer = MotorQuantizer()
        outputs = []
        for sample in (-26.4, -26.8, -27.1, -28.3):
            output = quantizer.preview({"11": sample})
            quantizer.commit(output)
            outputs.append(output["11"])
        self.assertEqual(outputs, [-26, -27, -27, -28])

    def test_preview_does_not_modify_state(self):
        quantizer = MotorQuantizer()
        quantizer.commit({"11": 10})
        self.assertEqual(quantizer.preview({"11": 12.2})["11"], 12)
        self.assertEqual(quantizer.positions["11"], 10)


if __name__ == "__main__":
    unittest.main()
