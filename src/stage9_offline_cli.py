"""Review a spoken saved-position request through real Stage 9 math, offline."""
from __future__ import annotations

import argparse
import json

from stage9_offline_preview import preview_spoken_station


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phrase", help='e.g. "go to position one"')
    parser.add_argument("--assumed-start", nargs=5, metavar=("J1", "J2", "J3", "J4", "J5"),
                        type=float, required=True,
                        help="FIVE hypothetical joint angles in degrees; NOT live feedback")
    parser.add_argument("--rpm", type=float, default=0.1,
                        help="Planning metadata only; never commands motor speed")
    args = parser.parse_args()
    try:
        result = preview_spoken_station(
            args.phrase, assumed_start_degrees=args.assumed_start, rpm=args.rpm)
    except (ValueError, RuntimeError, FileNotFoundError, KeyError, TypeError) as exc:
        parser.exit(2, f"PREVIEW REJECTED: {exc}\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
