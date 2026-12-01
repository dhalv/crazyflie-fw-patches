"""Minimal Crazyflie 2.1 + Flow deck v2 takeoff & post-takeoff hardening example.

Demonstrates:
  1. Setting `posCtlPid.thrustBase` before takeoff (47000 for Flow + Multi-ranger vs stock 36000)
     so the drone lifts straight off instead of scraping on the floor while vzKi winds up.
  2. Brisk lift-off (0.5 m/s) with a short estimator reset wait (0.1 s vs cflib's 2 s) to clear
     ground effect and the blind 0-10 cm optical-flow zone quickly.
  3. Applying `posCtlPid.rpLimit` (6 deg) and soft vertical tuning AFTER takeoff, and restoring all
     modified firmware parameters cleanly on exit.
"""
import argparse
import time

import cflib.crtp
from cflib.crazyflie import Crazyflie
from cflib.crazyflie.syncCrazyflie import SyncCrazyflie
from cflib.positioning.motion_commander import MotionCommander

RESET_WAIT_S = 0.1


def quick_commander(takeoff_velocity=0.5):
    """MotionCommander with a short estimator-reset wait and brisker lift-off velocity."""
    class QuickCommander(MotionCommander):
        def __enter__(self):
            self.take_off(velocity=takeoff_velocity)
            return self

        def _reset_position_estimator(self):
            self._cf.param.set_value('kalman.resetEstimation', '1')
            time.sleep(RESET_WAIT_S)
            self._cf.param.set_value('kalman.resetEstimation', '0')
            time.sleep(RESET_WAIT_S)

    return QuickCommander


def set_and_remember(param, name, value, saved):
    old = param.get_value(name)
    param.set_value(name, str(value))
    saved.append((name, old))
    print(f'{name}: {old} -> {value}')


def main():
    ap = argparse.ArgumentParser(description='Hardened Crazyflie Flow-deck takeoff & hover example.')
    ap.add_argument('--uri', default='radio://0/80/2M/E7E7E7E7E7')
    ap.add_argument('--height', type=float, default=0.30, help='hover height in metres (default 0.30)')
    ap.add_argument('--duration', type=float, default=6.0, help='hover duration in seconds (default 6.0)')
    ap.add_argument('--thrust-base', type=int, default=47000, help='pre-takeoff posCtlPid.thrustBase (0 = stock)')
    ap.add_argument('--rp-limit', type=float, default=6.0, help='post-takeoff posCtlPid.rpLimit in deg (0 = stock)')
    ap.add_argument('--takeoff-vel', type=float, default=0.5, help='lift-off climb speed in m/s (default 0.5)')
    args = ap.parse_args()

    cflib.crtp.init_drivers()
    saved = []
    with SyncCrazyflie(args.uri, cf=Crazyflie(rw_cache='./cache')) as scf:
        p = scf.cf.param
        try:
            if args.thrust_base > 0:
                set_and_remember(p, 'posCtlPid.thrustBase', args.thrust_base, saved)

            with quick_commander(args.takeoff_vel)(scf, default_height=args.height) as mc:
                time.sleep(1.5)
                if args.rp_limit > 0:
                    set_and_remember(p, 'posCtlPid.rpLimit', args.rp_limit, saved)
                print(f'Hovering at {args.height:.2f} m for {args.duration:.1f} s...')
                time.sleep(args.duration)
                mc.stop()
        finally:
            for name, old in saved:
                try:
                    p.set_value(name, str(old))
                except Exception:
                    pass


if __name__ == '__main__':
    main()
