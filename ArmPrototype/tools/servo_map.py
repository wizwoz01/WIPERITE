"""
Servo mapping utilities: convert angle (deg) to pulse width (microseconds)
and to PCA9685 12-bit counts, plus inverse mapping.

Usage examples:
  python tools/servo_map.py --angle 45
  python tools/servo_map.py --angle -90 --pulse-min 600 --pulse-max 2400 --angle-min -90 --angle-max 90

Defaults assume a 50Hz PWM frequency and a typical 1000-2000us pulse range.
"""
from typing import Tuple
import argparse
import math


def angle_to_pulse_us(angle_deg: float,
                      angle_min_deg: float = -90.0,
                      angle_max_deg: float = 90.0,
                      pulse_min_us: float = 1000.0,
                      pulse_max_us: float = 2000.0) -> float:
    """Map an angle in degrees to pulse width in microseconds.

    The mapping is linear between angle_min_deg->pulse_min_us and
    angle_max_deg->pulse_max_us. Angle outside range is clamped.
    """
    if angle_min_deg == angle_max_deg:
        raise ValueError('angle_min_deg must differ from angle_max_deg')
    a = max(min(angle_deg, angle_max_deg), angle_min_deg)
    frac = (a - angle_min_deg) / (angle_max_deg - angle_min_deg)
    return pulse_min_us + frac * (pulse_max_us - pulse_min_us)


def pulse_us_to_counts(pulse_us: float, freq_hz: float = 50.0) -> int:
    """Convert pulse width in microseconds to PCA9685 12-bit counts (0-4095).

    counts = round(pulse_us / period_us * 4096)
    where period_us = 1e6 / freq_hz
    """
    period_us = 1e6 / freq_hz
    counts = int(round(pulse_us / period_us * 4096.0))
    # clamp to valid range
    return max(0, min(4095, counts))


def angle_to_pca_counts(angle_deg: float,
                        angle_min_deg: float = -90.0,
                        angle_max_deg: float = 90.0,
                        pulse_min_us: float = 1000.0,
                        pulse_max_us: float = 2000.0,
                        freq_hz: float = 50.0) -> Tuple[int, float]:
    """Return (counts, pulse_us) for an input angle.
    """
    pulse = angle_to_pulse_us(angle_deg, angle_min_deg, angle_max_deg, pulse_min_us, pulse_max_us)
    counts = pulse_us_to_counts(pulse, freq_hz)
    return counts, pulse


def counts_to_pulse_us(counts: int, freq_hz: float = 50.0) -> float:
    period_us = 1e6 / freq_hz
    return counts / 4096.0 * period_us


def counts_to_angle(counts: int,
                    angle_min_deg: float = -90.0,
                    angle_max_deg: float = 90.0,
                    pulse_min_us: float = 1000.0,
                    pulse_max_us: float = 2000.0,
                    freq_hz: float = 50.0) -> float:
    pulse = counts_to_pulse_us(counts, freq_hz)
    if pulse_min_us == pulse_max_us:
        raise ValueError('pulse_min_us must differ from pulse_max_us')
    frac = (pulse - pulse_min_us) / (pulse_max_us - pulse_min_us)
    frac = max(0.0, min(1.0, frac))
    return angle_min_deg + frac * (angle_max_deg - angle_min_deg)


def linear_mm_to_pulse_us(linear_mm: float,
                          range_mm: float = 10.0,
                          pulse_min_us: float = 1000.0,
                          pulse_max_us: float = 2000.0) -> float:
    """Map a linear displacement in millimeters (0..range_mm) to pulse width in microseconds.

    Values outside [0, range_mm] are clamped.
    """
    if range_mm <= 0:
        raise ValueError('range_mm must be positive')
    x = max(0.0, min(linear_mm, range_mm))
    frac = x / range_mm
    return pulse_min_us + frac * (pulse_max_us - pulse_min_us)


def linear_mm_to_pca_counts(linear_mm: float,
                            range_mm: float = 10.0,
                            pulse_min_us: float = 1000.0,
                            pulse_max_us: float = 2000.0,
                            freq_hz: float = 50.0) -> tuple:
    """Return (counts, pulse_us) mapping for a linear mm input."""
    pulse = linear_mm_to_pulse_us(linear_mm, range_mm, pulse_min_us, pulse_max_us)
    counts = pulse_us_to_counts(pulse, freq_hz)
    return counts, pulse


def _cli():
    p = argparse.ArgumentParser(description='Map angle to PCA9685 counts')
    p.add_argument('--angle', type=float, required=True, help='angle in degrees')
    p.add_argument('--angle-min', type=float, default=-90.0)
    p.add_argument('--angle-max', type=float, default=90.0)
    p.add_argument('--pulse-min', type=float, default=1000.0, help='pulse min in microseconds')
    p.add_argument('--pulse-max', type=float, default=2000.0, help='pulse max in microseconds')
    p.add_argument('--freq', type=float, default=50.0, help='PWM frequency in Hz')
    args = p.parse_args()
    counts, pulse = angle_to_pca_counts(args.angle, args.angle_min, args.angle_max, args.pulse_min, args.pulse_max, args.freq)
    print(f'Angle {args.angle}° -> pulse {pulse:.1f}us -> counts {counts}')


def _cli_linear():
    p = argparse.ArgumentParser(description='Map linear mm to PCA9685 counts')
    p.add_argument('--mm', type=float, required=True, help='linear displacement in millimeters')
    p.add_argument('--range-mm', type=float, default=10.0, help='full travel in mm')
    p.add_argument('--pulse-min', type=float, default=1000.0, help='pulse min in microseconds')
    p.add_argument('--pulse-max', type=float, default=2000.0, help='pulse max in microseconds')
    p.add_argument('--freq', type=float, default=50.0, help='PWM frequency in Hz')
    args = p.parse_args()
    counts, pulse = linear_mm_to_pca_counts(args.mm, args.range_mm, args.pulse_min, args.pulse_max, args.freq)
    print(f'Mm {args.mm}mm (range {args.range_mm}mm) -> pulse {pulse:.1f}us -> counts {counts}')


if __name__ == '__main__':
    # Support two CLI modes depending on the first argument
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == 'linear':
        # drop the 'linear' token and run linear CLI
        sys.argv.pop(1)
        _cli_linear()
    else:
        _cli()


if __name__ == '__main__':
    _cli()
