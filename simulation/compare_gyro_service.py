"""Compare exported gyro A/B runs locally without changing the source logs."""

import argparse
from collections import defaultdict
from dataclasses import dataclass
from glob import glob
from pathlib import Path
import re
import sys


METRICS = (
    "reports", "recoveries", "report_gap_max_ms", "poll_max_ms",
    "latest_edge_service_max_us", "spi_max_us", "spi_wait_timeouts",
)


@dataclass(frozen=True)
class Run:
    path: Path
    direction: str
    service: str
    elapsed_ms: int
    outcome: str
    reason: str
    metrics: dict[str, int]
    timeouts: int
    reset_notices: int
    fault_records: int


def fields(line: str) -> dict[str, str]:
    return dict(re.findall(r"\b(\w+)=([^\s]+)", line))


def nonnegative(values: dict[str, str], key: str) -> int:
    if not re.fullmatch(r"[0-9]+", values.get(key, "")):
        raise ValueError(f"missing or invalid {key}")
    return int(values[key])


def read_run(path: Path) -> Run:
    content = path.read_text(encoding="utf-8-sig", errors="replace")
    if "LOG BUFFER OVERFLOW" in content:
        raise ValueError("log buffer overflow")
    lines = content.splitlines()
    starts = [i for i, line in enumerate(lines) if line.startswith("[RUN_START] ")]
    ends = [i for i, line in enumerate(lines) if line.startswith("[RUN_END] ")]
    if len(starts) != 1 or len(ends) != 1 or starts[0] >= ends[0]:
        raise ValueError("expected one complete run export")
    body = lines[starts[0] + 1:ends[0]]
    summary = [fields(line) for line in body if line.startswith("[GYRO RUN] ")]
    if len(summary) != 1:
        raise ValueError("expected one [GYRO RUN] summary from an A/B build")
    summary = summary[0]
    if summary.get("v") != "1" or summary.get("service") not in ("loop", "worker"):
        raise ValueError("unknown gyro summary version or service mode")
    footer = fields(lines[ends[0]])
    if footer.get("truncated") != "0" or any(line.startswith("[RUN_TRUNCATED]") for line in body):
        raise ValueError("truncated run")
    elapsed_ms = nonnegative(footer, "elapsed_ms")
    if not elapsed_ms or "outcome" not in footer or "reason" not in footer:
        raise ValueError("incomplete run footer")

    directions = {fields(line).get("turn", "").lower() for line in body
                  if line.startswith("[PARK FIELD START] ")}
    suffix = re.search(r"_(cw|ccw)\.txt$", path.name, re.IGNORECASE)
    if suffix:
        directions.add(suffix[1].lower())
    if directions - {"cw", "ccw"} or len(directions) > 1:
        raise ValueError("conflicting or invalid direction markers")
    direction = next(iter(directions), "unknown")
    return Run(
        path, direction, summary["service"], elapsed_ms, footer["outcome"],
        footer["reason"], {key: nonnegative(summary, key) for key in METRICS},
        sum(line.startswith("[GYRO] Sensor report timeout;") for line in body),
        sum(line.startswith("BNO085 was reset!") for line in body),
        sum(line.startswith("[GYRO FAULT] ") for line in body),
    )


def print_comparison(runs: list[Run]) -> None:
    print("| Log | Direction | Service | Seconds | Outcome | Reports | Recoveries | Timeout / reset notice | Fault records | Max report gap ms | Max poll gap ms | Max ready edge µs | Max SPI µs | SPI wait timeouts |")
    print("| --- | --- | --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |")
    grouped: dict[tuple[str, str], list[Run]] = defaultdict(list)
    for run in runs:
        m = run.metrics
        print(f"| {run.path.name} | {run.direction.upper()} | {run.service} | "
              f"{run.elapsed_ms / 1000:.3f} | {run.outcome} ({run.reason}) | "
              f"{m['reports']} | {m['recoveries']} | {run.timeouts} / {run.reset_notices} | "
              f"{run.fault_records} | {m['report_gap_max_ms']} | {m['poll_max_ms']} | "
              f"{m['latest_edge_service_max_us']} | {m['spi_max_us']} | {m['spi_wait_timeouts']} |")
        grouped[run.direction, run.service].append(run)

    print("\n| Direction | Service | Runs | Completed | Total minutes | Recoveries | Runs with recovery |")
    print("| --- | --- | ---: | ---: | ---: | ---: | ---: |")
    for (direction, service), group in sorted(grouped.items()):
        completed = sum(run.outcome == "completed" for run in group)
        minutes = sum(run.elapsed_ms for run in group) / 60000
        recoveries = [run.metrics["recoveries"] for run in group]
        print(f"| {direction.upper()} | {service} | {len(group)} | {completed} | "
              f"{minutes:.2f} | {sum(recoveries)} | {sum(count > 0 for count in recoveries)} |")

    proven_pairs = [direction.upper() for direction in ("cw", "ccw")
                    if (direction, "loop") in grouped and (direction, "worker") in grouped]
    print("\nDirections with both builds: " + (", ".join(proven_pairs) or "none"))
    print("Match the layout and starting pose from run notes. Early stops reduce exposure. "
          "The table does not measure physical clearance or certify reliability.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", help="Export paths or quoted glob patterns")
    args = parser.parse_args()
    paths: dict[Path, Path] = {}
    for argument in args.logs:
        for name in glob(argument) or [argument]:
            path = Path(name)
            paths[path.resolve()] = path

    runs = []
    for path in paths.values():
        try:
            runs.append(read_run(path))
        except (OSError, ValueError) as error:
            print(f"Excluded {path}: {error}", file=sys.stderr)
    if not runs:
        return 1
    print_comparison(runs)
    return int(len(runs) != len(paths))


if __name__ == "__main__":
    sys.exit(main())
