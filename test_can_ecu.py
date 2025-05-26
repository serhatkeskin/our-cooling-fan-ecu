"""Software-in-the-loop tests for the fictional CAN fan ECU (can_ecu.cpp).

A Python tester builds E2E-protected temperature frames and UDS requests, replays them
through the compiled ECU and decodes ISO-TP responses. Run: python3 -m unittest -v test_can_ecu
"""
import os
import random
import subprocess
import unittest

ECU = os.environ.get("CAN_ECU", "./can_ecu")
SENSOR_RANGE, E2E_FAILURE, LOST_COMMUNICATION = 0x011700, 0x011800, 0xC10000
TEST_FAILED, PENDING, CONFIRMED = 0x01, 0x04, 0x08


def crc8(data):
    """CRC-8 SAE J1850: polynomial 0x1D, initial value and final XOR 0xFF."""
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D if crc & 0x80 else crc << 1) & 0xFF
    return crc ^ 0xFF


class Bus:
    """Collects a stimulus script, runs it once and decodes what the ECU sent back."""

    def __init__(self):
        self.lines, self.time, self.counter = [], 0, 0

    def frame(self, can_id, data, gap=10):
        self.time += gap
        self.lines.append(f"{self.time} {can_id:03X}#{bytes(data).hex().upper()}")

    def temperature(self, celsius=None, raw=None, gap=10, counter=None, corrupt=False):
        value = raw if raw is not None else celsius + 40
        alive = self.counter if counter is None else counter
        self.counter = (alive + 1) & 0x0F
        crc = crc8([0x10, value, alive]) ^ (0x01 if corrupt else 0)
        self.frame(0x100, [value, alive, crc], gap)

    def request(self, *payload, gap=10):
        self.frame(0x7E0, [len(payload), *payload, *[0xAA] * (7 - len(payload))], gap)

    def run(self):
        out = subprocess.run([ECU], input="\n".join(self.lines) + "\n", text=True,
                             capture_output=True, check=True, timeout=10).stdout
        frames = [(int(i, 16), bytes.fromhex(d)) for i, d in (x.split("#") for x in out.split())]
        status = [d[0] for i, d in frames if i == 0x200]
        return status, isotp([d for i, d in frames if i == 0x7E8])


def isotp(frames):
    """Reassemble ISO-TP single and multi-frame responses, checking sequence numbers."""
    messages, pending, size, sequence = [], b"", 0, 0
    for data in frames:
        kind = data[0] >> 4
        if kind == 0:
            messages.append(data[1:1 + data[0]])
        elif kind == 1:
            size, pending, sequence = (data[0] & 0x0F) << 8 | data[1], data[2:], 1
        elif kind == 2:
            assert data[0] & 0x0F == sequence, "ISO-TP sequence error"
            pending, sequence = pending + data[1:], (sequence + 1) & 0x0F
            if len(pending) >= size:
                messages.append(pending[:size])
        else:
            raise AssertionError(f"unexpected frame {data.hex()}")
    return messages


def dtcs(response):
    """Decode a 0x59 0x02 response into {code: status}."""
    assert response[:2] == b"\x59\x02", response.hex()
    body = response[3:]
    return {int.from_bytes(body[i:i + 3], "big"): body[i + 3] for i in range(0, len(body), 4)}


FAN, FAIL_SAFE, STORED = 1, 2, 4


class HysteresisTest(unittest.TestCase):
    def test_switching_thresholds(self):
        bus = Bus()
        for t in [20, 94, 95, 93, 91, 90, 92]:
            bus.temperature(t)
        status, _ = bus.run()
        self.assertEqual(status, [0, 0, FAN, FAN, FAN, 0, 0])

    def test_valid_range_limits(self):
        bus = Bus()
        for t in [-40, 150]:
            bus.temperature(t)
        self.assertEqual(bus.run()[0], [0, FAN])


class EndToEndProtectionTest(unittest.TestCase):
    def test_crc_error_forces_fail_safe_and_confirms_after_three(self):
        bus = Bus()
        bus.temperature(60)
        for _ in range(3):
            bus.temperature(60, corrupt=True)
        bus.request(0x19, 0x02, 0xFF)
        status, responses = bus.run()
        self.assertEqual(status, [0, FAN | FAIL_SAFE, FAN | FAIL_SAFE, FAN | FAIL_SAFE | STORED])
        self.assertEqual(dtcs(responses[0]), {E2E_FAILURE: TEST_FAILED | PENDING | CONFIRMED})

    def test_single_glitch_stays_pending(self):
        bus = Bus()
        bus.temperature(60)
        bus.temperature(60, corrupt=True)
        bus.request(0x19, 0x02, CONFIRMED)
        bus.request(0x19, 0x02, PENDING)
        _, responses = bus.run()
        self.assertEqual(dtcs(responses[0]), {})
        self.assertEqual(dtcs(responses[1]), {E2E_FAILURE: TEST_FAILED | PENDING})

    def test_alive_counter_jump_is_an_integrity_fault(self):
        bus = Bus()
        bus.temperature(60, counter=0)
        bus.temperature(60, counter=2)
        self.assertEqual(bus.run()[0], [0, FAN | FAIL_SAFE])

    def test_counter_wraps_after_fifteen(self):
        bus = Bus()
        for _ in range(40):
            bus.temperature(60)
        self.assertEqual(set(bus.run()[0]), {0})

    def test_recovery_heals_after_three_good_frames_but_keeps_stored_dtc(self):
        bus = Bus()
        bus.temperature(60)
        for _ in range(3):
            bus.temperature(60, corrupt=True)
        for _ in range(3):
            bus.temperature(60)
        bus.request(0x19, 0x02, 0xFF)
        status, responses = bus.run()
        self.assertEqual(status[-3:], [FAN | FAIL_SAFE | STORED, FAN | FAIL_SAFE | STORED, STORED])
        self.assertEqual(dtcs(responses[0]), {E2E_FAILURE: CONFIRMED})


class SignalMonitorTest(unittest.TestCase):
    def test_invalid_signal_value_sets_range_dtc(self):
        bus = Bus()
        for _ in range(3):
            bus.temperature(raw=0xFF)
        bus.request(0x19, 0x02, 0xFF)
        status, responses = bus.run()
        self.assertEqual(status[-1], FAN | FAIL_SAFE | STORED)
        self.assertEqual(dtcs(responses[0]), {SENSOR_RANGE: TEST_FAILED | PENDING | CONFIRMED})

    def test_message_timeout_sets_lost_communication_dtc(self):
        bus = Bus()
        bus.temperature(60)
        bus.temperature(60, gap=50)
        bus.request(0x19, 0x02, 0xFF)
        status, responses = bus.run()
        self.assertEqual(status, [0, FAN | FAIL_SAFE])
        self.assertEqual(dtcs(responses[0]), {LOST_COMMUNICATION: TEST_FAILED | PENDING})

    def test_timeout_is_detected_while_only_the_tester_talks(self):
        bus = Bus()
        bus.temperature(60)
        for _ in range(3):
            bus.request(0x3E, 0x00, gap=40)
        bus.request(0x19, 0x02, 0xFF)
        status, responses = bus.run()
        self.assertEqual(status[-1], FAN | FAIL_SAFE | STORED)
        self.assertEqual(dtcs(responses[-1]), {LOST_COMMUNICATION: TEST_FAILED | PENDING | CONFIRMED})


class DiagnosticServicesTest(unittest.TestCase):
    def faulted_bus(self):
        bus = Bus()
        bus.temperature(60)
        for _ in range(3):
            bus.temperature(raw=0xFF, gap=40)
        return bus

    def test_multi_frame_dtc_report_and_count(self):
        bus = self.faulted_bus()
        bus.request(0x19, 0x02, 0xFF)
        bus.request(0x19, 0x01, CONFIRMED)
        _, responses = bus.run()
        self.assertEqual(set(dtcs(responses[0])), {SENSOR_RANGE, LOST_COMMUNICATION})
        self.assertEqual(responses[1], bytes([0x59, 0x01, 0x0D, 0x01, 0x00, 2]))

    def test_clear_requires_extended_session(self):
        bus = self.faulted_bus()
        bus.request(0x14, 0xFF, 0xFF, 0xFF)
        bus.request(0x10, 0x03)
        bus.request(0x14, 0xFF, 0xFF, 0xFF)
        bus.request(0x19, 0x01, CONFIRMED)  # the still-missing sensor may fail again, but is not confirmed yet
        _, responses = bus.run()
        self.assertEqual(responses[0], bytes([0x7F, 0x14, 0x7F]))
        self.assertEqual(responses[1], bytes([0x50, 0x03, 0x00, 0x32, 0x01, 0xF4]))
        self.assertEqual(responses[2], bytes([0x54]))
        self.assertEqual(responses[3][-1], 0)

    def test_read_data_by_identifier(self):
        bus = Bus()
        bus.temperature(97)
        bus.request(0x22, 0x01, 0x00)
        bus.request(0x22, 0xF1, 0x90)
        _, responses = bus.run()
        self.assertEqual(responses[0], bytes([0x62, 0x01, 0x00, 137, 1]))
        self.assertEqual(responses[1][3:], b"FANECU-SIM-0001")

    def test_negative_responses(self):
        bus = Bus()
        bus.request(0x31, 0x01)            # RoutineControl is not supported
        bus.request(0x22, 0x12, 0x34)      # unknown data identifier
        bus.request(0x22, 0xF1)            # wrong length
        bus.request(0x10, 0x02)            # programming session not supported
        bus.request(0x14, 0xFF, 0xFF, 0xFF)
        _, responses = bus.run()
        self.assertEqual(responses, [bytes([0x7F, 0x31, 0x11]), bytes([0x7F, 0x22, 0x31]),
                                     bytes([0x7F, 0x22, 0x13]), bytes([0x7F, 0x10, 0x12]),
                                     bytes([0x7F, 0x14, 0x7F])])


class RandomizedSafetyTest(unittest.TestCase):
    """Seeded fuzzing: arbitrary frames never crash the ECU, and any active fault keeps the fan on."""

    def test_random_traffic(self):
        rng = random.Random(14229)
        for _ in range(40):
            bus, expected = Bus(), 0
            for _ in range(200):
                choice = rng.random()
                if choice < 0.6:
                    bus.temperature(raw=rng.randrange(256), gap=rng.choice([5, 10, 10, 10, 45]),
                                    corrupt=rng.random() < 0.1)
                    expected += 1
                elif choice < 0.8:
                    bus.request(*[rng.randrange(256) for _ in range(rng.randrange(1, 8))])
                else:
                    can_id = rng.choice([0x7E0, 0x123, 0x7DF])
                    bus.frame(can_id, [rng.randrange(256) for _ in range(rng.randrange(9))])
            status, _ = bus.run()
            self.assertGreaterEqual(len(status), expected)
            for value in status:
                self.assertLess(value, 8)
                if value & FAIL_SAFE:
                    self.assertTrue(value & FAN)


if __name__ == "__main__":
    unittest.main()
