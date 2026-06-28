# pupper-actuator-bench

Bench-test Pupper v3 actuators (Steadywin GIM4305) over CAN, without the control
board or the full robot stack. You talk the **MIT / "Cheetah" CAN protocol**
straight to one motor from a laptop/Pi via a USB-to-CAN adapter.

This is a standalone repo so you can clone it directly onto the Raspberry Pi:

```bash
git clone <this-repo-url>
cd pupper-actuator-bench
```

> ⚠️ **Safety:** clamp the actuator to the bench before powering it. It can jolt
> when it enters motor mode. Start your bench supply with a **low current limit
> (~2–3 A)** so a miswire trips the supply instead of cooking a board. Keep the
> first `kp` small.

---

## What you need

- A Pupper v3 actuator (Steadywin GIM4305), **already flashed + configured** with
  Pupper's motor-driver firmware and given a **unique CAN ID**
  (see the [motor driver flashing doc](https://docs.google.com/document/d/13Q2YtWH1blkuMqkX6dE0ckYl6Gd8DabGtTVi1t2s_aY/edit)).
- A USB-to-CAN adapter that does **classic CAN @ 1 Mbps** and works with Linux
  SocketCAN. An **mjbots mjcanfd-usb** works great (native SocketCAN via gs_usb);
  a CANable 2.0 also works.
- The Pupper v3 **Power Board** (power distribution + CAN fan-out) or any way to
  get power + CAN to the motor.
- A variable bench supply (~20–24 V to match the DeWalt 20 V Max pack).
- **120 Ω** termination on the CAN bus (adapter jumper, actuator, or a resistor).

> **Run this on Linux** (the Raspberry Pi is perfect). The mjcanfd-usb's native
> SocketCAN path is Linux-only; on macOS the gs_usb path is unreliable.

---

## Wiring

```
Variable supply (~24 V, current limit ~2–3 A)  →  Power Board  +/−  input
Actuator             →  one CAN connector on the Power Board (gets V+ and CAN)
USB-CAN adapter      →  another connector on the SAME CAN group:
                          CANH ↔ CANH,  CANL ↔ CANL,  GND ↔ GND
                        (do NOT wire the adapter's V+ into the motor bus)
USB-CAN adapter      →  USB on the Pi
```

The Power Board has several connectors per CAN group (e.g. CAN1), all on the same
bus — plug the motor into one and the adapter into another. Connector pinout is in
the OSHW project: <https://oshwlab.com/gabrael_3548/pupper-v3-control-power-boards>

---

## Setup

```bash
# one-time: python deps
pip install -r requirements.txt          # just python-can

# every boot: bring up the CAN interface as CLASSIC CAN @ 1 Mbps
./can_up.sh                               # defaults to can0, 1 Mbps
```

`can_up.sh` runs the SocketCAN bring-up (classic CAN, no FD):

```bash
sudo ip link set can0 up type can bitrate 1000000 restart-ms 1000
```

Sanity-check traffic with `candump can0` in another terminal.

---

## Usage

```bash
# 1. Is the motor alive? Enter motor mode and print its reply state.
python spin_test.py --id 1 --alive

# 2. Set the current shaft position as zero (optional).
python spin_test.py --id 1 --zero

# 3. Gentle position sweep (soft impedance: low kp, small kd).
python spin_test.py --id 1 --spin --amp 0.5 --kp 8 --kd 1
```

`--id` is the actuator's CAN ID. `--channel` defaults to `can0`.

### ⚠️ Match the value ranges to your firmware

The MIT protocol packs position/velocity/torque/kp/kd into fixed bit-fields whose
**min/max ranges are defined by the firmware flashed on the motor**. If they don't
match, positions and torques will be wrong (or dangerous). The defaults in
`spin_test.py` are standard MIT values — **confirm them against the motor-driver
flashing doc** and override with flags or by editing the constants if needed:

```bash
python spin_test.py --id 1 --alive \
  --p-max 12.5 --v-max 30 --t-max 18 --kp-max 500 --kd-max 5
```

---

## Protocol reference (MIT / Cheetah, classic CAN)

Special command frames (data = 8 bytes, sent to the motor's CAN ID):

| Command          | Bytes                       |
|------------------|-----------------------------|
| Enter motor mode | `FF FF FF FF FF FF FF FC`   |
| Exit motor mode  | `FF FF FF FF FF FF FF FD`   |
| Set zero position| `FF FF FF FF FF FF FF FE`   |

Command frame packs: position (16-bit), velocity (12-bit), kp (12-bit),
kd (12-bit), torque feed-forward (12-bit). The motor replies to every command
with a frame containing its measured position, velocity, and current/torque.

Bus: **classic CAN, 11-bit IDs, 1 Mbps.** (Confirmed by `can_protocol: cheetah`
in the Pupper `control_board_hardware_interface`.)
