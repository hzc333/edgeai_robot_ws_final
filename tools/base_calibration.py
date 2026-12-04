# Copyright 2026 EdgeAI Robotics Challenge Team
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Calibrate one real robot's base_driver from its encoders, step by step.

Run while the robot's drivers run (robot_drivers.launch.py, or real_robot.launch.py);
each step updates config/real_robot/<robot>_base_driver.yaml, which
real_robot.launch.py hands to base_driver on the next start:

    pixi shell; source install/setup.bash
    python tools/base_calibration.py STEP --robot robot_1

In this order:

  ticks     Lift the robot. Mark a wheel, press Enter, turn the wheel --turns times by
            hand, press Enter: ticks_per_rev (3072 or 3200?).
  straight  Put the robot on the floor at a tape mark, press Enter, push it straight by
            hand along --distance metres, press Enter: wheel_radius_m.
  rotate    Mark the robot's heading, press Enter, turn it in place --turns times by
            hand, press Enter: wheel_separation_m.
  duty      Lift the robot so both wheels turn freely, and stop base_driver (only this
            tool may command the motors). Sweeps --duties forward, holding each for
            --hold seconds: static_duty and feedforward_duty_per_radps.

Pushing by hand keeps the motor loop out of the geometry steps. The motors are not
driven except in duty; there the wheels stop when the sweep ends or on Ctrl-C (and the
motor board stops them by itself 0.5 s after the last command).
"""

import argparse
import os
from pathlib import Path
import re
import sys
import threading
import time

DEFAULT_TICKS_PER_REV = 3072.0      # base_driver defaults
DEFAULT_RADIUS_M = 0.04921


def main():
    """Run one calibration step and update the parameter file."""
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('step', choices=('ticks', 'straight', 'rotate', 'duty'))
    parser.add_argument('--robot', default='robot_1')
    parser.add_argument('--name', default='', help='physical robot (label), noted in the file')
    parser.add_argument('--turns', type=float, default=10.0,
                        help='ticks: wheel turns (default 10); rotate: robot turns (use 3)')
    parser.add_argument('--distance', type=float, default=2.0, help='straight: metres')
    parser.add_argument('--duties', default='0.02,0.04,0.06,0.08,0.10,0.15,0.20,0.30',
                        help='duty: comma-separated duty cycles, all forward')
    parser.add_argument('--hold', type=float, default=2.0, help='duty: seconds per duty cycle')
    parser.add_argument('--output', default='',
                        help='parameter file (default config/real_robot/<robot>_base_driver.yaml)')
    parser.add_argument('--dry-run', action='store_true', help='print, do not write the file')
    options = parser.parse_args()

    from edgeai_common.config import find_config_dir
    from edgeai_robot_bringup import calibration
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from robp_interfaces.msg import DutyCycles, Encoders

    output = Path(options.output or find_config_dir() / 'real_robot'
                  / f'{options.robot}_base_driver.yaml')
    current = calibration.load_parameters(output)
    ticks_rev = current.get('ticks_per_rev', DEFAULT_TICKS_PER_REV)
    radius = current.get('wheel_radius_m', DEFAULT_RADIUS_M)
    os.environ.setdefault('CYCLONEDDS_URI', '<CycloneDDS><Domain><Discovery>'
                          '<MaxAutoParticipantIndex>200</MaxAutoParticipantIndex>'
                          '</Discovery></Domain></CycloneDDS>')
    rclpy.init()
    node = rclpy.create_node('base_calibration')
    encoders_topic = f'/{options.robot}/motor/encoders'
    duty_topic = f'/{options.robot}/motor/duty_cycles'
    lock = threading.Lock()
    samples = []                        # (receipt time, Encoders)

    def on_encoders(msg):
        with lock:
            samples.append((time.monotonic(), msg))

    node.create_subscription(Encoders, encoders_topic, on_encoders, 50)
    duty_pub = node.create_publisher(DutyCycles, duty_topic, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()

    def latest():
        with lock:
            return samples[-1][1] if samples else None

    def totals():
        msg = latest()
        return msg.encoder_left, msg.encoder_right

    def finish(values, note_detail):
        print(f'\nresult: {values}')
        if options.dry_run:
            print('(dry run: file not written)')
            return
        name = options.name or previous_name(output)
        note = (f'{options.robot}{" = " + name if name else ""}: base_driver calibration, '
                f'tools/base_calibration.py; last step {options.step} ({note_detail})')
        saved = calibration.save_parameters(output, values, note)
        print(f'written to {output}:\n  ' + '\n  '.join(f'{k}: {v}' for k, v in saved.items()))

    status = 0
    try:
        deadline = time.monotonic() + 5.0
        while latest() is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if latest() is None:
            sys.exit(f'no messages on {encoders_topic}: are the drivers running with the '
                     'robot_drivers.launch.py remappings, in the same ROS domain and middleware?')
        if options.step in ('ticks', 'straight', 'rotate'):
            input({'ticks': 'Lift the robot, mark a wheel, then press Enter.',
                   'straight': 'Robot at the start mark: press Enter.',
                   'rotate': 'Robot heading marked: press Enter.'}[options.step])
            start = totals()
            input({'ticks': f'Turn the wheel {options.turns:g} times by hand, then press Enter.',
                   'straight': f'Push the robot {options.distance:g} m straight, then press '
                               'Enter.',
                   'rotate': f'Turn the robot {options.turns:g} times in place, then press '
                             'Enter.'}[options.step])
            end = totals()
            left, right = end[0] - start[0], end[1] - start[1]
            print(f'ticks: left {left}, right {right}')
            if options.step == 'ticks':
                turned = [t for t in (left, right) if t]
                if len(turned) != 1:
                    print('note: both wheels counted; using the one that turned more')
                value = calibration.ticks_per_rev(max(left, right, key=abs), options.turns)
                finish({'ticks_per_rev': round(value)},
                       f'{options.turns:g} turns, {value:.1f} ticks/rev')
            elif options.step == 'straight':
                off = calibration.straightness(left, right)
                if off > 0.03:
                    print(f'warning: wheels differ by {off:.1%}; push straighter and repeat')
                value = calibration.wheel_radius(options.distance, left, right, ticks_rev)
                finish({'wheel_radius_m': round(value, 5)},
                       f'{options.distance:g} m at {ticks_rev:g} ticks/rev')
            else:
                if left * right > 0:
                    print('warning: both wheels turned the same way; turn in place and repeat')
                value = calibration.wheel_separation(options.turns, left, right, radius,
                                                     ticks_rev)
                finish({'wheel_separation_m': round(value, 4)},
                       f'{options.turns:g} turns, radius {radius:g} m')
        else:
            if node.count_publishers(duty_topic) > 1:
                sys.exit(f'another node publishes {duty_topic} (base_driver?): stop it first')
            input('Both wheels lifted and free to turn? Press Enter to start the sweep.')
            duties = [float(d) for d in options.duties.split(',')]
            results = {'left': [], 'right': []}
            for duty in duties:
                command = DutyCycles(duty_cycle_left=duty, duty_cycle_right=duty)
                start = time.monotonic()
                while time.monotonic() - start < options.hold:
                    duty_pub.publish(command)
                    time.sleep(0.05)
                with lock:      # the second half of the hold: steady speed
                    window = [m for t, m in samples if t >= start + options.hold / 2]
                if len(window) < 2:
                    sys.exit('too few encoder messages during the sweep')
                span = sum(_dt(a, b) for a, b in zip(window, window[1:]))
                speeds = []
                for side in ('left', 'right'):
                    ticks = sum(getattr(m, f'delta_encoder_{side}') for m in window[1:])
                    speed = ticks * 2 * 3.141592653589793 / ticks_rev / span
                    results[side].append((duty, speed))
                    speeds.append(speed)
                print(f'duty {duty:.2f}: left {speeds[0]:6.2f} rad/s, right {speeds[1]:6.2f} '
                      'rad/s')
            fits = {side: calibration.fit_motor(results[side]) for side in results}
            for side, (static, feedforward) in fits.items():
                print(f'{side}: static {static:.3f}, feedforward {feedforward:.4f} duty per '
                      f'rad/s')
            ratio = fits['left'][1] / fits['right'][1]
            if abs(ratio - 1) > 0.05:
                print(f"note: the motors differ by {abs(ratio - 1):.0%}; base_driver's PI "
                      'evens it out')
            finish({'static_duty': round(max(f[0] for f in fits.values()), 3),
                    'feedforward_duty_per_radps': round(
                        sum(f[1] for f in fits.values()) / 2, 4)},
                   f'duties {options.duties}')
    except (KeyboardInterrupt, EOFError):
        print('\naborted')
    except SystemExit as stop:
        print(stop, file=sys.stderr)
        status = 1
    finally:
        if options.step == 'duty':
            for _ in range(5):
                duty_pub.publish(DutyCycles())
                time.sleep(0.02)
        executor.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(status)


def previous_name(path):
    """Return the physical robot named in the parameter file's note, if any."""
    if not path.is_file():
        return ''
    match = re.match(r'# robot_\d = ([^:]+):', path.read_text())
    return match.group(1) if match else ''


def _dt(a, b):
    stamp = b.header.stamp.sec + b.header.stamp.nanosec * 1e-9
    return stamp - (a.header.stamp.sec + a.header.stamp.nanosec * 1e-9)


if __name__ == '__main__':
    main()
