"""
zero_calibrate - ONE command, zero only:

    ros2 run wheel_node_test_kf_f411 zero_calibrate --wheel FL
        the zero is the magnetic encoder's reading at the moment you run this
        (put the wheel at its zero position first)
    ros2 run wheel_node_test_kf_f411 zero_calibrate --wheel FL --hardcoded
        use this wheel's hardcoded reading from wheels.py (wheel can be anywhere)

The STM32 stores the zero in flash. A text record goes to
~/wheel_calibration_logs/<wheel>/<time>_zero/.
"""
import argparse
import os
import re
import sys

import rclpy
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Empty

from wheel_node_test_kf_f411 import calib_log, kf_plots, wheels
from wheel_node_test_kf_f411.calib_link import (
    ECHO_ZERO_NOT_SAVED, ECHO_ZERO_OK, ECHO_ZERO_NO_SENSOR, CalibLink)


def run(link, wheel, hardcoded, transcript=None):
    transcript = transcript or calib_log.Transcript()
    error = link.connect(wheel)
    if error:
        print(error)
        return 1
    if hardcoded:
        ok, result = link.send_zero(wheel)
        print(result)
        if ok:
            transcript.folder = record(link, wheel, result)
        return 0 if ok else 1
    codes = (ECHO_ZERO_OK, ECHO_ZERO_NOT_SAVED, ECHO_ZERO_NO_SENSOR)
    for _ in range(3):
        link.echoes.clear()
        link.pub_zero.publish(Empty())
        if link.wait_for(lambda: any(i in codes for i, _ in link.echoes), 5.0):
            break
    else:
        print('ZERO_CAL sent but the STM32 never confirmed it. Zero NOT verified - run again.')
        return 1
    code, value = next(e for e in link.echoes if e[0] in codes)
    reading = int(round(value))
    if code == ECHO_ZERO_NO_SENSOR:
        result = 'REFUSED: the AS5600 does not answer on I2C (wiring / power). Old zero kept.'
    else:
        result = f'Zero = magnetic encoder reading {reading} counts ({reading * 360.0 / 4096.0:.3f} deg).'
        result += ('\nWARNING: active now, but the FLASH WRITE FAILED - it will be lost at power-off.'
                   if code == ECHO_ZERO_NOT_SAVED else '\nStored in flash.')
        result += (f'\nHardcoded value for {wheel} is {wheels.MAG_ZERO_RAW[wheel]}; autocalibrate will put '
                   f'that back. To keep {reading}, set it in wheels.py.')
    print(result)
    transcript.folder = record(link, wheel, result)
    return 0 if code == ECHO_ZERO_OK else 1


def reading_in(result):
    """The counts value quoted in a zero_calibrate result text (0 if refused)."""
    found = re.search(r'reading (\d+) counts', result)
    return int(found.group(1)) if found else 0


def record(link, wheel, result):
    """Text record of this zero calibration, with 2 s of readings taken right after it."""
    out = calib_log.run_dir(wheel, 'zero')
    link.drain()
    link.raw_rows.clear()
    link.recording = True
    link.spin_for(2.0)
    link.recording = False
    with open(os.path.join(out, 'zero.txt'), 'w') as f:
        f.write(f'zero calibration, wheel {wheel}, {calib_log.now_text()}\n{result}\n')
    rows = link.raw_rows
    zero = wheels.MAG_ZERO_RAW[wheel] if 'hardcoded' in result else reading_in(result)
    t = [r[0] - rows[0][0] for r in rows]
    zeroed = [((r[1] - zero + 2048.0) % 4096.0 - 2048.0) * 360.0 / 4096.0 for r in rows]
    calib_log.write_table(
        os.path.join(out, 'readings_after_zero.txt'),
        ['2 s of readings right after; magnetic_zeroed_deg = angle from the zero (before harmonics correction)'],
        ['t_s', 'magnetic_raw_counts', 'magnetic_zeroed_deg', 'quad_raw_ticks', 'flags'],
        [t, [r[1] for r in rows], zeroed, [r[2] for r in rows], [r[4] for r in rows]])
    kf_plots.signals_figure(
        os.path.join(out, 'readings_after_zero.png'), f'wheel {wheel}: 2 s after the zero', t,
        [('magnetic raw (counts)', [(None, [r[1] for r in rows])]),
         ('angle from zero (deg)', [(None, zeroed)]),
         ('quad raw (ticks)', [(None, [r[2] for r in rows])])], hist=True)
    print(f'Record: {out}')
    return out


def main(args=None):
    argv = sys.argv if args is None else args
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--wheel', required=True, choices=sorted(wheels.MAG_ZERO_RAW))
    parser.add_argument('--hardcoded', action='store_true', help="send wheels.py's value instead of measuring")
    parsed = parser.parse_args(remove_ros_args(args=argv)[1:])
    rclpy.init(args=argv)
    link = CalibLink('zero_calibrate')
    try:
        with calib_log.Transcript() as transcript:
            code = run(link, parsed.wheel, parsed.hardcoded, transcript)
    finally:
        link.destroy_node()
        rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
