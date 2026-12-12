#!/usr/bin/env python3
"""LISTEN-ONLY check of the Jetson <-> Cube Orange MAVLink link (sends nothing to the FC).

  ~/mav_venv/bin/python mav_link_check.py                 # /dev/ttyPixhawk @ 921600, RTS/CTS, 15 s
  ~/mav_venv/bin/python mav_link_check.py --port /dev/ttyPixhawk --baud 921600 --secs 60

Link (since 2026-12-12): Cube TELEM2 (TX, RX, CTS, RTS, GND; +5V not connected) -> FTDI FT232
USB-serial (0403:6001) -> Orin USB, udev symlink /dev/ttyPixhawk, FTDI latency_timer 1 ms.
FC params (Mission Planner): SERIAL2_PROTOCOL 2, SERIAL2_BAUD 921, BRD_SER2_RTSCTS 1, then reboot.
(Older setup: 40-pin UART /dev/ttyTHS1; pass --port /dev/ttyTHS1 --no-rtscts for that.)

Loss is counted from MAVLink sequence numbers PER (sysid, compid): each sender has its own counter.
A link-wide loss % (MAVProxy's "link" figure) mixes senders and is inflated by sparse ones such as
sysid 1 / compid 0. The autopilot is sysid 1 / compid 1; judge the link on that line.

ArduPilot sends HEARTBEAT on every MAVLink port without being asked, so a heartbeat is enough to
prove wiring + baud. Other message rates depend on the FC's SR2_* stream params.
Exit code: 0 = heartbeat from an autopilot seen, 1 = nothing / garbage, 2 = port problem.
Run with the MAVROS node stopped (only one process can own the port).
"""
import argparse
import collections
import os
import subprocess
import sys
import time


def seq_loss(stream):
    """stream: iterable of ((sysid, compid), seq). Returns {(sysid, compid): (received, lost)}.
    MAVLink seq is 8-bit and counts per sender, so a gap is (seq - last - 1) mod 256. A sender that
    restarts (e.g. Cube reboot) shows one bogus gap; don't reboot during a loss measurement."""
    last, out = {}, {}
    for key, seq in stream:
        rx, lost = out.get(key, (0, 0))
        if key in last:
            lost += (seq - last[key] - 1) % 256
        last[key] = seq
        out[key] = (rx + 1, lost)
    return out


def main():
    from pymavlink import mavutil
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyPixhawk')
    ap.add_argument('--baud', type=int, default=921600)
    ap.add_argument('--secs', type=float, default=15.0)
    ap.add_argument('--no-rtscts', action='store_true', help='hardware flow control off (only if BRD_SER2_RTSCTS 0)')
    a = ap.parse_args()

    if not os.path.exists(a.port):
        print(f'FAIL: {a.port} does not exist'); return 2
    if not os.access(a.port, os.R_OK | os.W_OK):
        print(f'FAIL: no read/write access to {a.port} (need group dialout)'); return 2
    busy = subprocess.run(['fuser', a.port], capture_output=True, text=True).stdout.strip()
    if busy:
        print(f'FAIL: {a.port} is in use by PID(s) {busy} (MAVROS? uav-mission? nvgetty?)'); return 2

    m = mavutil.mavlink_connection(a.port, baud=a.baud, autoreconnect=False,
                                   source_system=255, source_component=0)
    m.set_rtscts(not a.no_rtscts)   # mavlink_connection() silently ignores an rtscts= keyword
    print(f'Listening on {a.port} @ {a.baud}, RTS/CTS {"off" if a.no_rtscts else "on"}, '
          f'for {a.secs:.0f} s (sending nothing)...')
    seqs = []
    counts = collections.Counter()
    hb = None
    bad = 0
    t_end = time.time() + a.secs
    while time.time() < t_end:
        msg = m.recv_match(blocking=True, timeout=0.5)
        if msg is None:
            continue
        t = msg.get_type()
        if t == 'BAD_DATA':
            bad += 1
            continue
        counts[(msg.get_srcSystem(), msg.get_srcComponent(), t)] += 1
        seqs.append(((msg.get_srcSystem(), msg.get_srcComponent()), msg.get_seq()))
        if t == 'HEARTBEAT' and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID and hb is None:
            hb = msg
            print(f'  HEARTBEAT from sys {msg.get_srcSystem()} comp {msg.get_srcComponent()}: '
                  f'autopilot {mavutil.mavlink.enums["MAV_AUTOPILOT"][msg.autopilot].name}, '
                  f'type {mavutil.mavlink.enums["MAV_TYPE"][msg.type].name}, '
                  f'armed {bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)}')
        if t == 'STATUSTEXT':
            print(f'  STATUSTEXT: {msg.text}')

    total = sum(counts.values())
    print(f'\n{total} messages, {bad} bad bytes/packets in {a.secs:.0f} s')
    for (sysid, comp, t), n in sorted(counts.items(), key=lambda kv: -kv[1])[:25]:
        print(f'  sys {sysid:3d} comp {comp:3d}  {t:28s} {n / a.secs:6.1f} Hz')
    print('Sequence loss per sender (judge the link on sys 1 comp 1, the autopilot):')
    for (sysid, comp), (rx, lost) in sorted(seq_loss(seqs).items()):
        print(f'  sys {sysid:3d} comp {comp:3d}  received {rx:6d}  lost {lost:5d}  '
              f'({100.0 * lost / max(rx + lost, 1):.2f} %)')
    if hb is not None:
        print('\nPASS: autopilot heartbeat received; wiring and baud are good.')
        return 0
    if bad:
        print('\nFAIL: bytes arrive but don\'t decode -> baud mismatch (check SERIAL2_BAUD = 921 and reboot) '
              'or SERIAL2_PROTOCOL is not MAVLink.')
    else:
        print('\nFAIL: nothing received -> swap TX/RX, check GND, FC powered, SERIAL2_PROTOCOL 2, '
              'and that the cable is on TELEM2.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
