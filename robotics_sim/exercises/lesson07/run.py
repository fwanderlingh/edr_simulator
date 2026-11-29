"""Run the student's saved Lesson 7 policy and controllers; no reference fallback."""

import argparse
import time
from robotics_sim.sim.escape_room import EscapeRoom


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', default='output/escape')
    parser.add_argument('--duration', type=float, default=120)
    parser.add_argument('--dt', type=float, default=1/240)
    parser.add_argument('--gui', action='store_true', help='Show the PyBullet scene in real time.')
    args = parser.parse_args()
    with EscapeRoom(dt=args.dt, duration=args.duration, gui=args.gui) as room:
        try:
            while room.outcome == 'RUNNING':
                room.step()
                if args.gui:
                    time.sleep(args.dt)
        finally:
            room.export(args.output)
        print(f'{room.outcome}: {room.sim.time:.3f} s, {room.path:.3f} m, {room.collisions} collisions')


if __name__ == '__main__':
    main()
