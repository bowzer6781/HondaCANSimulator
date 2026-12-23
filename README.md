# HondaCANSimulator

A CAN bus simulator for the Hondata S300 ECU, designed for testing CAN gauges and dash displays without a running engine. Outputs all S300 ECU messages via a PCAN USB device.

## Requirements

- Python 3.8+
- [PCAN driver](https://www.peak-system.com/PCAN-USB.199.0.html) from Peak System (for hardware output)
- PCAN USB adapter

```
pip install -r requirements.txt
```

## Usage

```bash
# Default — PCAN_USBBUS1, 500 kbps, 100 Hz
python hondata_s300_sim.py

# Different PCAN channel
python hondata_s300_sim.py --channel PCAN_USBBUS2

# Different bitrate
python hondata_s300_sim.py --bitrate 1000000

# Test without hardware (virtual bus)
python hondata_s300_sim.py --interface virtual -v

# Show live values in the console
python hondata_s300_sim.py -v
```

## Simulated Messages

All message IDs match the Hondata S300 DBC specification.

| CAN ID | Name | Signals | Rate |
|--------|------|---------|------|
| 0x660 | RPM_SPEED_GEAR | RPM, Speed, Gear, Voltage | 100 Hz |
| 0x661 | TEMPERATURES | IAT, ECT | 100 Hz |
| 0x662 | TPS_MAP | TPS, MAP | 100 Hz |
| 0x663 | INJ_IGN | Injection PW, Ignition advance | 100 Hz |
| 0x664 | LAMBDA | Equivalence ratio, Lambda | 100 Hz |
| 0x665 | KNOCK | Knock count | 10 Hz |
| 0x666 | CAM_ANGLE | Target / actual VTC cam angle | 10 Hz |
| 0x667 | ANALOG_0_3 | Analog inputs 0–3 | 10 Hz |
| 0x668 | ANALOG_4_7 | Analog inputs 4–7 | 10 Hz |
| 0x669 | ETHANOL | Flex fuel frequency, duty, content | 10 Hz |

## Drive Cycle

The simulator runs a looping 40-second engine cycle:

1. **Cold idle** (0–8s) — fast idle settling, coolant warming up
2. **Acceleration** (8–16s) — 1st to 4th gear, RPM sweeping to 7000
3. **Steady cruise** (16–26s) — 3200 RPM, partial throttle, VTC active
4. **Deceleration** (26–34s) — engine braking back to idle speed
5. **Idle** (34–40s) — returns to base idle before repeating

## DBC Files

The `Hondata_S300.dbc` and `Hondata_K-Pro.dbc` files are included for use with CAN analysis tools such as CANalyzer, PCAN-View, or SavvyCAN.
