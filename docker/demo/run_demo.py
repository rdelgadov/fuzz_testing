#!/usr/bin/env python
"""Run the upstream test_fuzzing.py driver on the example behavior and check the report.

Usage: run_demo.py <repo_dir> <report_dir>
"""
from __future__ import print_function

import glob
import json
import os
import runpy
import sys

import demo_behavior


def run_fuzzer(repo_dir, report_dir):
    sys.path.insert(0, repo_dir)
    sys.argv = [os.path.join(repo_dir, "test_fuzzing.py"), report_dir]
    runpy.run_path(sys.argv[0], init_globals={"state_machine": demo_behavior.build()},
                   run_name="__main__")


def summarize(report_dir):
    summary = {}
    for state_dir in sorted(glob.glob(os.path.join(report_dir, "*"))):
        label = os.path.basename(state_dir)
        runs, errors, outcomes, messages = 0, 0, {}, {}
        for path in glob.glob(os.path.join(state_dir, "*_report.json")):
            with open(path) as handle:
                for line in handle:
                    entry = json.loads(line)
                    runs += 1
                    if "error" in entry:
                        errors += 1
                        messages[entry["error"]] = messages.get(entry["error"], 0) + 1
                    else:
                        outcomes[entry["output"]] = outcomes.get(entry["output"], 0) + 1
        summary[label] = (runs, errors, outcomes, messages)
    return summary


def main():
    repo_dir, report_dir = sys.argv[1], sys.argv[2]
    run_fuzzer(repo_dir, report_dir)
    summary = summarize(report_dir)
    ok = True
    print("[demo] fuzz report in %s" % report_dir)
    for label in demo_behavior.CLEAN_STATES + demo_behavior.BUGGY_STATES:
        if label not in summary:
            print("[demo] %-12s missing from report" % label)
            ok = False
            continue
        runs, errors, outcomes, messages = summary[label]
        expected_runs = 1 if label == "INIT" else 100
        buggy = label in demo_behavior.BUGGY_STATES
        verdict = runs == expected_runs and ((errors > 0) if buggy else (errors == 0))
        ok = ok and verdict
        print("[demo] %-12s %s runs=%3d errors=%3d outcomes=%s errors_seen=%s -> %s" % (
            label, "seeded-bug" if buggy else "clean     ", runs, errors,
            json.dumps(outcomes, sort_keys=True), json.dumps(messages, sort_keys=True),
            "ok" if verdict else "UNEXPECTED"))
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
