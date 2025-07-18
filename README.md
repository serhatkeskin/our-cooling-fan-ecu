# Cooling fan ECU simulation

`can_ecu.cpp` is a fictional C++17 cooling fan ECU that runs on a desktop. Frames arrive on standard input in a candump-like format (`<time_ms> <id>#<hex>`) and responses go to standard output. No physical ECU, vehicle bus or HIL bench is used, and all thresholds and DTC numbers are illustrative.

| CAN ID | Direction | Content |
|---|---|---|
| 0x100 | sensor to ECU | temperature + 40, 4-bit alive counter, CRC-8 SAE J1850 over data ID 0x10 and payload |
| 0x200 | ECU | bit 0 fan, bit 1 fail-safe active, bit 2 confirmed DTC stored |
| 0x7E0 / 0x7E8 | tester / ECU | UDS (ISO 14229) over ISO-TP (ISO 15765-2), multi-frame responses |

Behaviour:

- The fan switches on at 95 °C and off at 90 °C, keeping its state in between.
- Three monitors run on every frame: signal range (-40 to 150 °C, 0xFF invalid), E2E integrity (CRC and alive counter) and message timeout (no 0x100 frame for more than 30 ms).
- A failing sample forces the fan on at once (fail-safe). A fault becomes a confirmed DTC after three failing samples and heals after three good ones; the confirmed DTC stays stored until cleared.
- UDS services: 0x10 session control (default, extended), 0x3E tester present, 0x22 read data by identifier (0x0100 live data, 0xF190 identification), 0x19 sub-functions 0x01 and 0x02 (DTC count and list by status mask), 0x14 clear DTCs (extended session only). Unsupported requests get negative responses 0x11, 0x12, 0x13, 0x31 or 0x7F.

`test_can_ecu.py` is the Python software-in-the-loop (SIL) tester. It builds E2E-protected frames, injects faults (corrupted CRC, counter jumps, invalid values, timeouts), reassembles ISO-TP responses and decodes DTC status bytes. Fifteen tests cover hysteresis, debouncing, healing, every UDS service, negative responses and seeded random traffic (8,000 frames) that must never crash the ECU or leave the fan off during a fault.

```sh
c++ -std=c++17 -O2 can_ecu.cpp -o can_ecu
python3 -m unittest -v test_can_ecu
./check.sh   # strict build, Clang analyzer, ASan/UBSan tests, coverage gate (macOS)
```
