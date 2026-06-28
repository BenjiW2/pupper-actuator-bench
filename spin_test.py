#!/usr/bin/env python3
"""Bench-test a Pupper v3 actuator (Steadywin GIM4305) over classic CAN.

Talks the MIT / "Cheetah" CAN protocol directly to one motor via a SocketCAN
interface (e.g. an mjbots mjcanfd-usb or CANable brought up with ./can_up.sh).

Examples:
    python spin_test.py --id 1 --alive          # enter motor mode, print reply
    python spin_test.py --id 1 --zero           # set current position as zero
    python spin_test.py --id 1 --spin --amp 0.5 --kp 8 --kd 1

SAFETY: clamp the actuator down, use a low supply current limit, start kp small.

The MIT protocol packs values into fixed bit-fields whose ranges are set by the
MOTOR FIRMWARE. The defaults below are standard MIT values -- confirm them against
the Pupper motor-driver flashing doc and override with the --*-max flags if needed.
"""
import argparse
import time

import can

# ---- Special command frames (8 data bytes) ----
ENTER_MOTOR_MODE = bytes([0xFF] * 7 + [0xFC])
EXIT_MOTOR_MODE = bytes([0xFF] * 7 + [0xFD])
SET_ZERO = bytes([0xFF] * 7 + [0xFE])


class Ranges:
    """Min/max for each packed field. Symmetric except kp/kd (>= 0)."""

    def __init__(self, p_max, v_max, t_max, kp_max, kd_max):
        self.p_min, self.p_max = -p_max, p_max
        self.v_min, self.v_max = -v_max, v_max
        self.t_min, self.t_max = -t_max, t_max
        self.kp_min, self.kp_max = 0.0, kp_max
        self.kd_min, self.kd_max = 0.0, kd_max


def _f2u(x, lo, hi, bits):
    x = max(lo, min(hi, x))
    return int((x - lo) * ((1 << bits) - 1) / (hi - lo))


def _u2f(x, lo, hi, bits):
    return x * (hi - lo) / ((1 << bits) - 1) + lo


def pack_cmd(p, v, kp, kd, t, r: Ranges) -> bytes:
    """Pack an impedance command: tau = kp*(p - q) + kd*(v - qd) + t."""
    pi_ = _f2u(p, r.p_min, r.p_max, 16)
    vi = _f2u(v, r.v_min, r.v_max, 12)
    ki = _f2u(kp, r.kp_min, r.kp_max, 12)
    di = _f2u(kd, r.kd_min, r.kd_max, 12)
    ti = _f2u(t, r.t_min, r.t_max, 12)
    return bytes(
        [
            pi_ >> 8,
            pi_ & 0xFF,
            vi >> 4,
            ((vi & 0xF) << 4) | (ki >> 8),
            ki & 0xFF,
            di >> 4,
            ((di & 0xF) << 4) | (ti >> 8),
            ti & 0xFF,
        ]
    )


def unpack_reply(data: bytes, r: Ranges):
    """Decode a motor reply -> (can_id, position, velocity, torque)."""
    can_id = data[0]
    pi_ = (data[1] << 8) | data[2]
    vi = (data[3] << 4) | (data[4] >> 4)
    ti = ((data[4] & 0xF) << 8) | data[5]
    return (
        can_id,
        _u2f(pi_, r.p_min, r.p_max, 16),
        _u2f(vi, r.v_min, r.v_max, 12),
        _u2f(ti, r.t_min, r.t_max, 12),
    )


class Motor:
    def __init__(self, bus: can.BusABC, motor_id: int, ranges: Ranges):
        self.bus = bus
        self.id = motor_id
        self.r = ranges

    def _send(self, data: bytes):
        self.bus.send(
            can.Message(arbitration_id=self.id, data=data, is_extended_id=False)
        )

    def _txrx(self, data: bytes, timeout=1.0):
        self._send(data)
        msg = self.bus.recv(timeout=timeout)
        if msg is None:
            return None
        return unpack_reply(msg.data, self.r)

    def enter(self):
        return self._txrx(ENTER_MOTOR_MODE)

    def exit(self):
        return self._txrx(EXIT_MOTOR_MODE)

    def zero(self):
        return self._txrx(SET_ZERO)

    def command(self, p=0.0, v=0.0, kp=0.0, kd=0.0, t=0.0):
        return self._txrx(pack_cmd(p, v, kp, kd, t, self.r))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--id", type=int, required=True, help="actuator CAN ID")
    ap.add_argument("--channel", default="can0", help="SocketCAN channel (default can0)")
    ap.add_argument("--interface", default="socketcan", help="python-can interface")

    action = ap.add_mutually_exclusive_group(required=True)
    action.add_argument("--alive", action="store_true",
                        help="enter motor mode and print the reply state")
    action.add_argument("--zero", action="store_true",
                        help="set the current shaft position as zero")
    action.add_argument("--spin", action="store_true",
                        help="run a gentle position sweep")

    ap.add_argument("--amp", type=float, default=0.5, help="sweep amplitude (rad)")
    ap.add_argument("--kp", type=float, default=8.0, help="position gain for --spin")
    ap.add_argument("--kd", type=float, default=1.0, help="damping gain for --spin")

    # Firmware-defined packing ranges (CONFIRM against the flashing doc).
    ap.add_argument("--p-max", type=float, default=12.5, help="position range +/- (rad)")
    ap.add_argument("--v-max", type=float, default=30.0, help="velocity range +/- (rad/s)")
    ap.add_argument("--t-max", type=float, default=18.0, help="torque range +/- (Nm)")
    ap.add_argument("--kp-max", type=float, default=500.0, help="kp max")
    ap.add_argument("--kd-max", type=float, default=5.0, help="kd max")
    args = ap.parse_args()

    ranges = Ranges(args.p_max, args.v_max, args.t_max, args.kp_max, args.kd_max)
    bus = can.Bus(interface=args.interface, channel=args.channel)
    motor = Motor(bus, args.id, ranges)

    def show(label, reply):
        if reply is None:
            print(f"{label}: NO REPLY (check power, CAN ID, wiring, termination)")
        else:
            cid, p, v, t = reply
            print(f"{label}: id={cid}  pos={p:+.3f} rad  vel={v:+.3f} rad/s  tau={t:+.3f} Nm")

    try:
        if args.zero:
            show("enter", motor.enter())
            time.sleep(0.1)
            show("zero", motor.zero())
            return

        # --alive and --spin both need motor mode first
        show("enter", motor.enter())
        time.sleep(0.1)

        if args.alive:
            # send a passive command (all zero gains) to read a fresh state
            show("state", motor.command())
            return

        if args.spin:
            print(f"Sweeping +/-{args.amp} rad  (kp={args.kp}, kd={args.kd}). Ctrl-C to stop.")
            t0 = time.time()
            try:
                while True:
                    # smooth triangle-ish sweep using a sine
                    import math
                    phase = (time.time() - t0) * 1.0  # ~1 rad/s of phase
                    p_des = args.amp * math.sin(phase)
                    reply = motor.command(p=p_des, kp=args.kp, kd=args.kd)
                    show(f"p_des={p_des:+.2f}", reply)
                    time.sleep(0.02)  # 50 Hz
            except KeyboardInterrupt:
                print("\nstopping...")
    finally:
        # always relax the motor on exit
        show("exit", motor.exit())
        bus.shutdown()


if __name__ == "__main__":
    main()
