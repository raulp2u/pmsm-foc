#!/usr/bin/env python3
"""Build the host model with the production control and ADC/PWM callbacks."""
import argparse
from pathlib import Path
import re
import subprocess
import tempfile


ROOT = Path(__file__).resolve().parents[1]


def user_section(source, name):
    pattern = rf"/\* USER CODE BEGIN {name} \*/(.*?)/\* USER CODE END {name} \*/"
    return re.search(pattern, source, flags=re.S)[1].strip()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--noise-mv", type=float, default=50, help="uniform analog noise peak per current channel")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--angle", type=float, default=60, help="initial electrical angle in degrees")
    parser.add_argument("--load", type=float, default=0, help="constant resisting torque from I/f onward, in N m")
    parser.add_argument("--seconds", type=int, default=90)
    parser.add_argument("--trace", type=Path, help="optional CSV path")
    args = parser.parse_args()
    if not (0 <= args.noise_mv <= 3300 and 0 < args.seed < 2**32 and 0 <= args.angle < 360
            and args.load >= 0 and 5 < args.seconds <= 600):
        parser.error("invalid noise, seed, rotor angle, load or duration")

    source = (ROOT / "Core/Src/main.c").read_text()
    functions = user_section(source, "4")
    start = functions.index("static void start_pipeline(void)")
    stop = functions.index("void Drive_TimerUpdate(void)", start)
    with tempfile.TemporaryDirectory(prefix="pmsm-sim-") as temp:
        work = Path(temp)
        (work / "drive_control.inc").write_text("\n\n".join([
            user_section(source, "PTD"),
            user_section(source, "PV"),
            functions[:start] + functions[stop:],
        ]))
        binary = work / "startup"
        subprocess.run([
            "cc", "-O3", "-std=c11", "-Wall", "-Wextra", "-Werror",
            "-I", str(work), str(ROOT / "tools/startup_model.c"), "-lm", "-o", str(binary),
        ], check=True)
        cli = [str(binary), str(args.noise_mv / 1000), str(args.seed), str(args.angle),
               str(args.load), str(args.seconds)]
        if args.trace:
            cli.append(str(args.trace))
        subprocess.run(cli, check=True)


if __name__ == "__main__":
    main()
