#!/usr/bin/env python3
"""Independently verify a finite capture CSV; never modify the input file."""

from __future__ import annotations

import argparse
import collections
import csv
import json
import os
from pathlib import Path
import re
import sys


REQUIRED_COLUMNS = {
    "record_index", "consumer_monotonic_ns", "dt_ms", "counter16", "delta_mod65536"
}
UNSIGNED_INTEGER = re.compile(r"[0-9]+\Z")
MAX_ERROR_SAMPLES = 200


def positive_count(value: str) -> int:
    try:
        parsed = int(value) if UNSIGNED_INTEGER.fullmatch(value) else 0
    except ValueError:
        parsed = 0
    if parsed <= 0:
        raise argparse.ArgumentTypeError("expectedN must be a positive integer")
    return parsed


def verify(path: Path, expected_n: int) -> dict:
    errors = []
    error_counts = collections.Counter()
    count = 0
    first_counter = last_counter = None
    first_timestamp = last_timestamp = None
    previous_counter = previous_timestamp = None
    wrap_count = 0
    step_one_count = 0

    def fail(kind: str, index=None, **details) -> None:
        error_counts[kind] += 1
        if len(errors) < MAX_ERROR_SAMPLES:
            errors.append({"kind": kind, "index": index, **details})

    def integer(row, column: str, index: int, line: int):
        raw = row.get(column)
        if raw is None or not UNSIGNED_INTEGER.fullmatch(raw.strip()):
            fail("invalid_integer", index, column=column, value=raw, csv_line=line)
            return None
        try:
            return int(raw.strip())
        except ValueError:
            fail("invalid_integer", index, column=column, value=raw, csv_line=line)
            return None

    try:
        with path.open("r", encoding="utf-8-sig", newline="") as source:
            reader = csv.DictReader(source, strict=True)
            names = reader.fieldnames
            if names is None:
                fail("missing_header")
            else:
                missing = sorted(REQUIRED_COLUMNS.difference(names))
                if missing:
                    fail("missing_columns", columns=missing)
                duplicate_columns = sorted(
                    name for name, n in collections.Counter(names).items() if n > 1
                )
                if duplicate_columns:
                    fail("duplicate_columns", columns=duplicate_columns)
                if not missing and not duplicate_columns:
                    for index, row in enumerate(reader):
                        count += 1
                        line = reader.line_num
                        if None in row:
                            fail("extra_fields", index, fields=row[None], csv_line=line)
                        actual_index = integer(row, "record_index", index, line)
                        timestamp = integer(row, "consumer_monotonic_ns", index, line)
                        counter = integer(row, "counter16", index, line)
                        supplied_delta = integer(row, "delta_mod65536", index, line)
                        if actual_index is not None and actual_index != index:
                            fail("record_index_mismatch", index,
                                 expected=index, actual=actual_index, csv_line=line)
                        if counter is not None and not 0 <= counter <= 65535:
                            fail("counter_out_of_range", index, actual=counter, csv_line=line)
                            counter = None
                        if supplied_delta is not None and not 0 <= supplied_delta <= 65535:
                            fail("delta_out_of_range", index, actual=supplied_delta, csv_line=line)
                            supplied_delta = None
                        if index == 0:
                            first_counter = counter
                            first_timestamp = timestamp
                            if supplied_delta is not None and supplied_delta != 0:
                                fail("stored_delta_mismatch", index, expected=0,
                                     actual=supplied_delta, csv_line=line)
                        else:
                            if timestamp is not None and previous_timestamp is not None:
                                if timestamp <= previous_timestamp:
                                    fail("timestamp_not_increasing", index,
                                         previous=previous_timestamp, actual=timestamp, csv_line=line)
                            if counter is not None and previous_counter is not None:
                                # The CSV delta is checked against the observed pair, independently
                                # of the required sequence. A dishonest delta cannot conceal a gap.
                                observed_delta = (counter - previous_counter) % 65536
                                if observed_delta != 1:
                                    fail("nonconsecutive_step", index, previous=previous_counter,
                                         actual=counter, observed_delta=observed_delta, csv_line=line)
                                else:
                                    step_one_count += 1
                                if supplied_delta is not None and supplied_delta != observed_delta:
                                    fail("stored_delta_mismatch", index, expected=observed_delta,
                                         actual=supplied_delta, csv_line=line)
                                if previous_counter == 65535 and counter == 0:
                                    wrap_count += 1
                        # Compare every row with its position in the expected modulo sequence.
                        # A value may legitimately recur after 65536 frames, so global uniqueness
                        # is deliberately not an acceptance criterion.
                        if counter is not None and first_counter is not None:
                            expected_counter = (first_counter + index) % 65536
                            if counter != expected_counter:
                                fail("modular_sequence_mismatch", index, expected=expected_counter,
                                     actual=counter, csv_line=line)
                        last_counter = counter
                        last_timestamp = timestamp
                        previous_counter = counter
                        previous_timestamp = timestamp
    except (OSError, UnicodeError, csv.Error) as exc:
        fail("input_error", count, message=str(exc))

    if count == 0:
        fail("empty_csv", 0)
    if count != expected_n:
        fail("record_count_mismatch", count, expected=expected_n, actual=count)
    total_errors = sum(error_counts.values())
    duration_ns = (
        last_timestamp - first_timestamp
        if first_timestamp is not None and last_timestamp is not None else None
    )
    return {
        "passed": total_errors == 0,
        "input": str(path),
        "expected_records": expected_n,
        "records": count,
        "first_counter": first_counter,
        "last_counter": last_counter,
        "first_timestamp_ns": first_timestamp,
        "last_timestamp_ns": last_timestamp,
        "duration_ns": duration_ns,
        "duration_s": duration_ns / 1_000_000_000 if duration_ns is not None else None,
        "consecutive_steps": step_one_count,
        "wraps_65535_to_0": wrap_count,
        "expected_wraps": (
            (first_counter + expected_n - 1) // 65536 if first_counter is not None else None
        ),
        "error_count": total_errors,
        "error_counts": dict(sorted(error_counts.items())),
        "errors": errors,
        "error_samples_omitted": total_errors - len(errors),
        "timestamp_source": "consumer_monotonic_ns (dt_ms is not used for acceptance)",
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="capture CSV to read")
    parser.add_argument("expectedN", type=positive_count, help="required number of CSV records")
    parser.add_argument("--output", type=Path, help="also save the JSON report to this path")
    args = parser.parse_args(argv)
    if args.output:
        try:
            same_path = args.path.resolve() == args.output.resolve()
            same_inode = args.output.exists() and args.path.exists() and os.path.samefile(args.path, args.output)
        except (OSError, RuntimeError) as exc:
            parser.error(f"cannot validate output path: {exc}")
        if same_path or same_inode:
            parser.error("--output must not refer to the input CSV")
    report = verify(args.path, args.expectedN)
    if args.output:
        try:
            with args.output.open("w", encoding="utf-8", newline="\n") as target:
                json.dump(report, target, ensure_ascii=False, indent=2, allow_nan=False)
                target.write("\n")
        except OSError as exc:
            report["passed"] = False
            report["report_write_error"] = str(exc)
    json.dump(report, sys.stdout, ensure_ascii=False, indent=2, allow_nan=False)
    sys.stdout.write("\n")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
