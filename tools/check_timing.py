"""Recalculate intervals from the annotated demo, without hardware."""
import csv
from collections import Counter
from decimal import Decimal
from pathlib import Path

source = Path(__file__).resolve().parents[1] / "docs" / "strike-times.csv"
with source.open(encoding="utf-8", newline="") as stream:
    times = [Decimal(row["time_s"]) for row in csv.DictReader(stream)]

intervals = [b - a for a, b in zip(times, times[1:])]
if not intervals or min(intervals) <= 0:
    raise ValueError("Expected at least two increasing timestamps")
print(f"{len(times)} strikes, span {times[-1]-times[0]} s")
print(f"Mean interval: {sum(intervals)/len(intervals):.3f} s")
for interval, count in sorted(Counter(intervals).items()):
    print(f"{interval} s: {count}")
