#!/usr/bin/env python3
"""
Hondata S300 CAN Bus Simulator
Outputs all S300 ECU CAN messages via a PCAN USB device for gauge testing.

Usage:
    python hondata_s300_sim.py                    # PCAN_USBBUS1, 500kbps, 100Hz
    python hondata_s300_sim.py --channel PCAN_USBBUS2
    python hondata_s300_sim.py --interface virtual  # test without hardware
    python hondata_s300_sim.py -v                  # verbose output
"""

import can
import struct
import time
import math
import random
import argparse
import sys
from dataclasses import dataclass, field

# ---------------------------------------------------------------------------
# CAN message IDs (from Hondata_S300.dbc)
# ---------------------------------------------------------------------------
MSG_RPM_SPEED_GEAR = 0x660  # 1632 - RPM, Speed, Gear, Voltage        6 bytes
MSG_TEMPERATURES   = 0x661  # 1633 - IAT, ECT                          4 bytes
MSG_TPS_MAP        = 0x662  # 1634 - TPS, MAP                          4 bytes
MSG_INJ_IGN        = 0x663  # 1635 - Injection PW, Ignition advance    4 bytes
MSG_LAMBDA         = 0x664  # 1636 - Equivalence ratio, Lambda         4 bytes
MSG_KNOCK          = 0x665  # 1637 - Knock count                       2 bytes
MSG_CAM_ANGLE      = 0x666  # 1638 - Target / actual VTC cam angle     4 bytes
MSG_ANALOG_0_3     = 0x667  # 1639 - Analog inputs 0-3                 8 bytes
MSG_ANALOG_4_7     = 0x668  # 1640 - Analog inputs 4-7                 8 bytes
MSG_ETHANOL        = 0x669  # 1641 - Flex fuel: freq, duty, content    3 bytes


# ---------------------------------------------------------------------------
# Engine state
# ---------------------------------------------------------------------------
@dataclass
class EngineState:
    # Drivetrain
    rpm:         float = 850.0
    speed:       float = 0.0
    gear:        int   = 0
    voltage:     float = 14.2

    # Temperatures (degC)
    iat:         float = 25.0   # intake air temp — ambient at startup
    ect:         float = 20.0   # coolant temp — cold at startup

    # Fuelling / ignition
    tps:         float = 2.0    # throttle %
    map_kpa:     float = 35.0   # manifold absolute pressure kPa
    inj_ms:      float = 2.5    # injection pulse width ms
    ign_deg:     float = 15.0   # ignition advance degrees (positive = advance)
    lambda_val:  float = 1.0    # stoichiometric

    # Knock
    knock_count: int   = 0

    # VTC cam angles (degrees)
    target_cam:  int   = 0
    actual_cam:  int   = 0

    # Flex fuel
    ethanol_pct: int   = 0      # E0 by default

    # Internal simulation variables (not sent on CAN)
    sim_time:    float = 0.0
    target_rpm:  float = 850.0
    _last_knock: float = 0.0    # time of last knock event


# ---------------------------------------------------------------------------
# Signal encoders — all signals in this DBC are big-endian & byte-aligned
# ---------------------------------------------------------------------------
LAMBDA_FACTOR  = 0.0000305185   # raw 32768 ≈ lambda 1.0
ANALOG_FACTOR  = 0.00122070     # 12-bit ADC: 0-5 V over 0-4096

def encode_rpm_speed_gear(s: EngineState) -> bytes:
    rpm_raw     = max(0, min(0xFFFF, int(round(s.rpm))))
    speed_raw   = max(0, min(0xFFFF, int(round(s.speed))))
    gear_raw    = max(0, min(0xFF,   s.gear))
    voltage_raw = max(0, min(0xFF,   int(round(s.voltage / 0.1))))
    return struct.pack('>HHBB', rpm_raw, speed_raw, gear_raw, voltage_raw)


def encode_temperatures(s: EngineState) -> bytes:
    iat_raw = max(0, min(0xFFFF, int(round(s.iat))))
    ect_raw = max(0, min(0xFFFF, int(round(s.ect))))
    return struct.pack('>HH', iat_raw, ect_raw)


def encode_tps_map(s: EngineState) -> bytes:
    tps_raw = max(0, min(0xFFFF, int(round(s.tps))))
    map_raw = max(0, min(0xFFFF, int(round(s.map_kpa / 0.1))))
    return struct.pack('>HH', tps_raw, map_raw)


def encode_inj_ign(s: EngineState) -> bytes:
    inj_raw = max(0, min(0xFFFF, int(round(s.inj_ms / 0.001))))
    ign_raw = max(-32768, min(32767, int(round(s.ign_deg))))  # signed
    return struct.pack('>Hh', inj_raw, ign_raw)


def encode_lambda(s: EngineState) -> bytes:
    raw = max(0, min(0xFFFF, int(round(s.lambda_val / LAMBDA_FACTOR))))
    return struct.pack('>HH', raw, raw)  # EquivalenceRatio == Lambda in S300


def encode_knock(s: EngineState) -> bytes:
    return struct.pack('>H', max(0, min(0xFFFF, s.knock_count)))


def encode_cam_angle(s: EngineState) -> bytes:
    return struct.pack('>HH', s.target_cam, s.actual_cam)


def _analog_raw(volts: float) -> int:
    return max(0, min(0xFFFF, int(round(volts / ANALOG_FACTOR))))


def encode_analog_0_3(s: EngineState) -> bytes:
    # Demonstrate a few useful analog channels:
    # A0 = simulated wideband voltage (0.5-4.5V AFR sensor output)
    wbo2_v = 0.5 + (s.lambda_val - 0.68) / (1.36 - 0.68) * 4.0
    wbo2_v = max(0.5, min(4.5, wbo2_v))
    return struct.pack('>HHHH',
                       _analog_raw(wbo2_v),
                       _analog_raw(2.5),    # A1 placeholder
                       _analog_raw(2.5),    # A2 placeholder
                       _analog_raw(2.5))    # A3 placeholder


def encode_analog_4_7(s: EngineState) -> bytes:
    return struct.pack('>HHHH',
                       _analog_raw(2.5),
                       _analog_raw(2.5),
                       _analog_raw(2.5),
                       _analog_raw(2.5))


def encode_ethanol(s: EngineState) -> bytes:
    freq_raw  = 100                                     # Hz (flex sensor output)
    duty_raw  = max(0, min(0xFF, int(50.0 / 2.56)))    # ~50% duty cycle
    content   = max(0, min(0xFF, s.ethanol_pct))
    return struct.pack('BBB', freq_raw, duty_raw, content)


# ---------------------------------------------------------------------------
# Engine simulation — 40-second drive cycle (loops)
# ---------------------------------------------------------------------------
CYCLE_LEN = 40.0  # seconds

def update_state(s: EngineState, dt: float):
    s.sim_time += dt
    t = s.sim_time % CYCLE_LEN

    if t < 8.0:
        # --- Cold idle ---
        s.target_rpm  = 1200.0 - t * 50.0   # settle from fast idle
        s.tps         = 2.0
        s.gear        = 0
        s.speed       = 0.0
        s.target_cam  = 0

    elif t < 16.0:
        # --- Acceleration 1st–4th gear ---
        prog = (t - 8.0) / 8.0              # 0 → 1
        s.target_rpm  = 1500.0 + prog * 5500.0
        s.tps         = 20.0 + prog * 75.0
        s.gear        = max(1, min(4, int(prog * 4) + 1))
        s.speed       = prog * 110.0
        s.target_cam  = int(prog * 25)      # VTC opens under load

    elif t < 26.0:
        # --- Steady cruise ---
        s.target_rpm  = 3200.0 + math.sin(t * 0.5) * 150.0
        s.tps         = 35.0
        s.gear        = 4
        s.speed       = 110.0
        s.target_cam  = 20

    elif t < 34.0:
        # --- Deceleration / engine braking ---
        prog = (t - 26.0) / 8.0
        s.target_rpm  = 3200.0 - prog * 2400.0
        s.tps         = max(0.0, 35.0 - prog * 33.0)
        s.gear        = max(0, int((1 - prog) * 4))
        s.speed       = 110.0 - prog * 110.0
        s.target_cam  = max(0, int(20 - prog * 20))

    else:
        # --- Return to idle ---
        s.target_rpm  = 850.0
        s.tps         = 2.0
        s.gear        = 0
        s.speed       = 0.0
        s.target_cam  = 0

    # Smooth RPM toward target (time constant ~0.3s)
    rpm_alpha = min(1.0, dt / 0.3)
    s.rpm += (s.target_rpm - s.rpm) * rpm_alpha
    s.rpm  = max(500.0, s.rpm)
    s.rpm += random.gauss(0, 10)             # idle flutter noise

    # MAP: vacuum at light throttle, rising with load
    if s.tps < 5.0:
        # Idle/closed throttle — high vacuum
        s.map_kpa = 25.0 + (s.rpm / 1000.0) * 3.0
    else:
        s.map_kpa = 25.0 + (s.tps / 100.0) * 180.0

    # Injection PW (ms): roughly load × RPM proportional
    s.inj_ms = 0.8 + (s.map_kpa / 200.0) * 8.0 + random.gauss(0, 0.05)
    s.inj_ms = max(0.5, s.inj_ms)

    # Ignition advance: more at high RPM/low load, less under boost
    base_ign = 8.0 + (s.rpm / 1000.0) * 3.0
    if s.map_kpa > 101.3:
        base_ign -= (s.map_kpa - 101.3) * 0.15   # pull timing under boost
    s.ign_deg = max(-10.0, min(42.0, base_ign))

    # Lambda: stoich cruise, slight enrichment under load
    if s.tps > 70.0:
        target_lambda = 0.87
    elif s.tps < 3.0:
        target_lambda = 1.03
    else:
        target_lambda = 0.98
    s.lambda_val += (target_lambda - s.lambda_val) * min(1.0, dt * 2.0)
    s.lambda_val = max(0.7, min(1.5, s.lambda_val))

    # VTC cam: actual lags target
    s.actual_cam = int(s.actual_cam + (s.target_cam - s.actual_cam) * min(1.0, dt * 4.0))

    # Coolant warmup: takes ~5 minutes to reach operating temp
    if s.ect < 90.0:
        s.ect += dt * 0.25
    s.ect = min(95.0, s.ect)

    # Intake air (slightly above ambient, rises with load)
    s.iat = 25.0 + (s.rpm / 1000.0) * 2.0 + s.tps * 0.3

    # Knock: occasional random event at high load
    if s.rpm > 4000 and s.tps > 60.0 and random.random() < dt * 0.05:
        if s.sim_time - s._last_knock > 2.0:
            s.knock_count += 1
            s._last_knock = s.sim_time


# ---------------------------------------------------------------------------
# Main loop
# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(
        description='Hondata S300 CAN simulator — outputs ECU messages via PCAN')
    parser.add_argument('--channel',   default='PCAN_USBBUS1',
                        help='PCAN channel name (default: PCAN_USBBUS1)')
    parser.add_argument('--bitrate',   type=int, default=500_000,
                        help='CAN bitrate in bps (default: 500000)')
    parser.add_argument('--interface', default='pcan',
                        choices=['pcan', 'virtual'],
                        help='python-can interface (default: pcan; use virtual for testing without hardware)')
    parser.add_argument('--rate',      type=float, default=100.0,
                        help='Core message transmit rate in Hz (default: 100)')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='Print live sensor values to console')
    args = parser.parse_args()

    print("Hondata S300 CAN Simulator")
    print(f"  Interface : {args.interface}")
    if args.interface == 'pcan':
        print(f"  Channel   : {args.channel}")
        print(f"  Bitrate   : {args.bitrate:,} bps")
    print(f"  TX rate   : {args.rate} Hz (aux msgs at {args.rate/10:.0f} Hz)")
    print("  Ctrl+C to stop\n")

    # Open CAN bus
    try:
        if args.interface == 'pcan':
            bus = can.interface.Bus(channel=args.channel,
                                    interface='pcan',
                                    bitrate=args.bitrate)
        else:
            bus = can.interface.Bus(interface='virtual', channel='test')
    except can.CanError as exc:
        print(f"ERROR: Could not open CAN interface: {exc}")
        if args.interface == 'pcan':
            print("  • Check that the PCAN driver is installed (https://www.peak-system.com/)")
            print("  • Verify the USB device is plugged in")
            print("  • Try --interface virtual to run without hardware")
        sys.exit(1)

    state   = EngineState()
    interval = 1.0 / args.rate
    tick    = 0

    try:
        while True:
            loop_start = time.perf_counter()

            update_state(state, interval)

            # Core messages — sent every tick
            core_msgs = [
                can.Message(arbitration_id=MSG_RPM_SPEED_GEAR,
                            data=encode_rpm_speed_gear(state), is_extended_id=False),
                can.Message(arbitration_id=MSG_TEMPERATURES,
                            data=encode_temperatures(state),   is_extended_id=False),
                can.Message(arbitration_id=MSG_TPS_MAP,
                            data=encode_tps_map(state),        is_extended_id=False),
                can.Message(arbitration_id=MSG_INJ_IGN,
                            data=encode_inj_ign(state),        is_extended_id=False),
                can.Message(arbitration_id=MSG_LAMBDA,
                            data=encode_lambda(state),         is_extended_id=False),
            ]

            # Auxiliary messages — every 10th tick (~10 Hz)
            aux_msgs = []
            if tick % 10 == 0:
                aux_msgs = [
                    can.Message(arbitration_id=MSG_KNOCK,
                                data=encode_knock(state),      is_extended_id=False),
                    can.Message(arbitration_id=MSG_CAM_ANGLE,
                                data=encode_cam_angle(state),  is_extended_id=False),
                    can.Message(arbitration_id=MSG_ANALOG_0_3,
                                data=encode_analog_0_3(state), is_extended_id=False),
                    can.Message(arbitration_id=MSG_ANALOG_4_7,
                                data=encode_analog_4_7(state), is_extended_id=False),
                    can.Message(arbitration_id=MSG_ETHANOL,
                                data=encode_ethanol(state),    is_extended_id=False),
                ]

            for msg in core_msgs + aux_msgs:
                try:
                    bus.send(msg)
                except can.CanError as exc:
                    print(f"\nTX error: {exc}")

            if args.verbose and tick % 10 == 0:
                gear_str = str(state.gear) if state.gear > 0 else 'N'
                print(
                    f"RPM {state.rpm:5.0f}  "
                    f"Speed {state.speed:5.1f}kph  "
                    f"Gear {gear_str}  "
                    f"TPS {state.tps:5.1f}%  "
                    f"MAP {state.map_kpa:6.1f}kPa  "
                    f"ECT {state.ect:4.1f}°C  "
                    f"IGN {state.ign_deg:+5.1f}°  "
                    f"λ {state.lambda_val:.3f}  "
                    f"Knock {state.knock_count}",
                    end='\r'
                )

            tick += 1
            elapsed = time.perf_counter() - loop_start
            sleep = interval - elapsed
            if sleep > 0:
                time.sleep(sleep)

    except KeyboardInterrupt:
        print("\n\nStopped by user.")
    finally:
        bus.shutdown()
        print("CAN bus closed.")


if __name__ == '__main__':
    main()
