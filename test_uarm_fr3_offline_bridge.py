import unittest

from uarm_fr3_offline_bridge import OfflineBridge, SCALE


def sample(t, enabled=True, fresh=True, raw=None):
    return {"t": t, "enabled": enabled, "fresh": fresh,
            "raw": raw if raw is not None else [1500] * 7,
            "q": [0, 0, 0, -1.9, 0, 1.7, 0]}


class BridgeTests(unittest.TestCase):
    def test_reference_and_all_directions(self):
        bridge = OfflineBridge()
        s = sample(0)
        self.assertEqual(bridge.step(s)["target"], s["q"])
        s = sample(0.1, raw=[1510] * 7)
        out = bridge.step(s)["target"]
        for i in range(7):
            self.assertAlmostEqual(out[i] - s["q"][i], (-1 if i == 3 else 1) * 10 * SCALE)

    def test_timeout_requires_release_and_new_reference(self):
        bridge = OfflineBridge()
        bridge.step(sample(0))
        self.assertEqual(bridge.step(sample(1))["status"], "stopped")
        self.assertEqual(bridge.step(sample(1.1))["status"], "stopped")
        self.assertEqual(bridge.step(sample(1.2, enabled=False))["status"], "disabled")
        s = sample(1.3, raw=[1600] * 7)
        self.assertEqual(bridge.step(s)["target"], s["q"])

    def test_input_loss_and_invalid_values_stop(self):
        for change in ({"fresh": False}, {"raw": [float('nan')] * 7}, {"enabled": 1}):
            bridge = OfflineBridge()
            bridge.step(sample(0))
            s = sample(.1)
            s.update(change)
            self.assertEqual(bridge.step(s)["status"], "stopped")
            self.assertIsNone(bridge.step(sample(.2))["target"])

    def test_limit_violation_stops(self):
        bridge = OfflineBridge()
        bridge.step(sample(0))
        s = sample(.1, raw=[1500, 1500, 1500, 0, 1500, 1500, 1500])
        self.assertEqual(bridge.step(s)["status"], "stopped")

    def test_disable_then_reference_again(self):
        bridge = OfflineBridge()
        bridge.step(sample(0))
        self.assertIsNone(bridge.step(sample(.1, enabled=False))["target"])
        s = sample(.2, raw=[1550] * 7)
        self.assertEqual(bridge.step(s)["target"], s["q"])


if __name__ == "__main__":
    unittest.main()
