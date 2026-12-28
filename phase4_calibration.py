"""Read-only assessment of independently measured straight and turning trials."""

import argparse
import json
import math
from pathlib import Path
from robot_navigation import number


def assess(trials):
    reports = []
    for kind in ("straight", "left", "right"):
        group = [v for v in trials if v["kind"] == kind]
        if len(group) < 3:
            raise ValueError("provide at least three trials each for straight, left and right")
        rates, errors, stop = [], [], []
        for v in group:
            # Positive magnitudes for forward and CCW. CW turns are negative.
            ref, observed, elapsed, coast = (
                v[k] for k in ("reference", "observed", "seconds", "stopping_m")
            )
            if (
                not all(number(x) for x in (ref, observed, elapsed, coast))
                or elapsed <= 0
                or coast < 0
            ):
                raise ValueError("invalid measured trial")
            sign = -1 if kind == "right" else 1
            if ref * sign <= 0 or observed * sign <= 0:
                raise ValueError("unexpected movement direction")
            rates.append(abs(ref) / elapsed)
            errors.append(abs(observed - ref))
            stop.append(coast)
        reports.append(
            dict(
                kind=kind,
                n=len(group),
                max_rate=max(rates),
                min_rate=min(rates),
                max_abs_error=max(errors),
                max_stopping_m=max(stop),
            )
        )
    return dict(
        trials=reports,
        units="metres, radians and seconds",
        verified=False,
        note="Observed extrema only. Independently review uncertainty, latency and terrain margins.",
    )


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("measurements", type=Path)
    args = cli.parse_args()
    print(json.dumps(assess(json.loads(args.measurements.read_text())), indent=2, allow_nan=False))
