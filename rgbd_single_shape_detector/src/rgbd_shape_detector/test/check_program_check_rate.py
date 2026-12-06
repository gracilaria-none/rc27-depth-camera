"""Check detector processing budget against a saved sequence of ROS payloads."""

import argparse
import json
from pathlib import Path
from statistics import median


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('records', type=Path, help='JSON array of detection payloads')
    parser.add_argument('--rate-hz', type=float, default=10.0)
    args = parser.parse_args()
    records = json.loads(args.records.read_text(encoding='utf-8'))
    durations = [frame['stats']['total_ms'] for frame in records
                 if frame['status'] == 'ok']
    if args.rate_hz <= 0 or len(durations) < 10:
        parser.error('use a positive rate and at least 10 successful detection frames')
    budget_ms = 1000.0 / args.rate_hz
    typical_ms = median(durations)
    if typical_ms > budget_ms:
        parser.exit(1, f'Median processing {typical_ms:.1f} ms exceeds {budget_ms:.1f} ms\n')


if __name__ == '__main__':
    main()
