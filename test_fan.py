"""Replay synthetic input sequences against the compiled fan controller."""
import subprocess
import unittest

OFF, ON, FAULT = "0 0", "1 0", "1 1"


class FanTest(unittest.TestCase):
    def replay(self, samples, expected):
        process = subprocess.run(
            ["./fan_ecu"], input="\n".join(map(str, samples)),
            text=True, capture_output=True, check=True,
        )
        self.assertEqual(process.stdout.splitlines(), expected)

    def test_warm_up(self):
        self.replay([20, 90, 94, 95, 96], [OFF, OFF, OFF, ON, ON])

    def test_cool_down(self):
        self.replay([100, 94, 91, 90, 89], [ON, ON, ON, OFF, OFF])

    def test_hysteresis(self):
        self.replay([93, 95, 93, 90, 93], [OFF, ON, ON, OFF, OFF])

    def test_valid_limits(self):
        self.replay([-40, 150], [OFF, ON])

    def test_out_of_range(self):
        self.replay([-41, 151], [FAULT, FAULT])

    def test_dropout_and_recovery(self):
        self.replay([80, "NA", "NA", 92, 85], [OFF, FAULT, FAULT, ON, OFF])


if __name__ == "__main__":
    unittest.main()
