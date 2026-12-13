---
venue: ICRA
year: 2021
repo: rdelgadov__fuzz_testing
url: https://github.com/rdelgadov/fuzz_testing
commit: 6ddcce6
paper: Fuzz Testing in Behavior-Based Robotics
languages: Python 2
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.bash, docker/demo/run_demo.py, docker/demo/fuzz_demo/package.xml, docker/demo/fuzz_demo/demo_behavior.py
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: synthetic (example SMACH behavior with seeded bugs; repo's configuration/config.json)
demo: Unmodified test_fuzzing.py fuzzes a 6-state SMACH behavior (repo config state names, 3 seeded bugs) 100 times per state and the per-state JSON report is checked to flag exactly the buggy states
run_command: docker build --progress=plain -t osrr/rdelgadov__fuzz_testing:demo . && docker run --rm --name osrr_fuzz -e ROS_DOMAIN_ID=31 osrr/rdelgadov__fuzz_testing:demo
result: partial
result_detail: "Fuzzer runs end to end (2 runs): 501 executions, errors only in the 3 seeded-bug states (ROTATESTATE 26/100 IndexError, FIND_PERSON 42/100 and 39/100 KeyError, ASK_TO_SEAT 100/100), clean states 0 errors, RESULT PASS; paper's Bender RoboCup behaviors and README's example not released"
fixes: wrote an example SMACH behavior as a ROS package (README's bundled example is missing); injected the undefined state_machine global through runpy and piped the package name to the Python 2 input() prompt; roscore started in the container; rosparam-fuzzing thread crashes (upstream TypeError) left as is
image_size: 1.28 GB
build_minutes: 1
work_minutes: 30
date: "2026-12-13"
---

## Summary

fuzz_testing is the grammar-based fuzzer for SMACH behaviors (ROS 1, Python 2) from Delgado, Campusano and Bergel,
"Fuzz Testing in Behavior-Based Robotics", ICRA 2021 (pp. 9375-9381, doi:10.1109/ICRA48506.2021.9561259).
The repository has only the fuzzer (`fuzzer.py`), a driver template (`test_fuzzing.py`) and an example
configuration from the Bender robot's behaviors. Neither the behaviors the paper evaluated nor the "small example"
the README mentions are included. I wrote an example SMACH behavior with three seeded bugs, using the state names
and userdata keys from the repo's `configuration/config.json`, and ran the unmodified upstream driver on it in a
ROS Melodic container. The fuzzer ran each state 100 times and wrote per-state JSON reports. Errors appeared in
all three buggy states and in none of the clean ones (`[demo] RESULT: PASS`). The result is partial because
the paper's experiment (Bender's RoboCup@Home behaviors and an expert panel rating the bugs found) cannot be reproduced.

**How the paper was identified:** the index gave no title. The repository has no citation, but the README
describes "A simple grammar fuzzer for SMACH behavior", and the code (`test_fuzzing.py`) mentions the "bender Robot"
and is authored by "Rodrigo Delgado". The owner's GitHub profile is Rodrigo Alexis Delgado Vega (Universidad de
Chile). A web search found the ICRA 2021 paper "Fuzz Testing in Behavior-Based Robotics" by Rodrigo Delgado, Miguel
Campusano and Alexandre Bergel (Universidad de Chile publications site; Crossref DOI 10.1109/ICRA48506.2021.9561259).
That abstract describes a fuzzer for SMACH/ROS state-machine behaviors released under MIT. The last commit is
2021-04-12, just before ICRA 2021. Confidence is high.

## Repository

- `fuzzer.py`: the `Fuzzer` class. Its grammar covers strings, ints, floats, booleans, typed arrays and dict
  userdata. It expands nonterminals at random (max 10), and `eval`s the term into a Python value. It builds
  `UserData` per state, using per-state types/grammars from the config and the `list`/`text` key heuristics, and
  fuzzes rosparams. `run_with_save_data` executes a state and logs input, pre/post rosparams, outcome or error, and time.
- `test_fuzzing.py`: a driver template. It needs a global `state_machine` (the import is commented out), asks for
  a ROS package name with Python 2 `input()`, runs each state 100 times (once without input keys) and appends JSON
  lines to `<report>/<STATE>/<datetime>_report.json`.
- `configuration/config.json`: an example config for the Bender states (MOVESTATE, ROTATESTATE, FIND_PERSON,
  ASK_TO_SEAT, COMPARE_NAMES, ...).
- No build system, tests or Docker files.

## Steps

1. Read the code. It uses Python 2 syntax (`print "..."`, `e.message`) and needs rospy, smach and rospkg, so the
   target is ROS 1 Melodic. The base image `ros:melodic-ros-base-bionic` already points apt to
   `snapshots.ros.org/melodic/final`, so `apt-get install ros-melodic-smach ros-melodic-smach-ros` works without key fixes.
2. Driver gaps: `state_machine` is undefined and the config package is read through `rospkg`. I added
   `docker/demo/fuzz_demo/` as a ROS package (`package.xml`; the image copies the repo's `config.json` into
   `configuration/`) with `demo_behavior.py`, which defines 6 states:
   - clean states: INIT (no input keys), MOVESTATE (reads the fuzzed `moved` rosparam) and GREAT;
   - seeded bugs: ROTATESTATE (sector table indexed by `int(angle)//90`), FIND_PERSON (no entry for the `'failed'`
     look direction) and ASK_TO_SEAT (assumes the text contains "my name is").
   `docker/demo/run_demo.py` runs the unmodified `test_fuzzing.py` through `runpy.run_path`, with `state_machine`
   injected via `init_globals` and the report dir as `argv[1]`. It then summarizes the reports.
   `run_demo.bash` starts roscore, waits for it, and pipes `'fuzz_demo'` to the `input()` prompt.
3. First build took about 1 minute. The first run passed on the first try. The log shows an upstream bug in the rosparam fuzzing thread:
   ```
   File "/opt/fuzz_testing/fuzzer.py", line 189, in fuzz_ros_params
     self.fuzz_params(params)
   TypeError: fuzz_params() takes exactly 1 argument (2 given)
   ```
   `fuzz_params` also refers to an undefined global `params`. The background thread therefore dies at once, and the
   "external input" fuzzing of the template's `params` dict never happens. Per-state params from the config
   (`moved` = y/n for MOVESTATE/ROTATESTATE) are still fuzzed, as the roughly 50/50 succeeded/aborted split of
   MOVESTATE shows. I did not patch upstream files.
4. A second run also gave PASS, with similar counts. The image runs as the non-root user `fuzz`, and each run takes about 4 s.

## Result

```
[demo] fuzz report in /tmp/tmp.BLbfZIWuOg
[demo] INIT         clean      runs=  1 errors=  0 outcomes={"succeeded": 1} errors_seen={} -> ok
[demo] MOVESTATE    clean      runs=100 errors=  0 outcomes={"aborted": 52, "succeeded": 48} errors_seen={} -> ok
[demo] GREAT        clean      runs=100 errors=  0 outcomes={"succeeded": 100} errors_seen={} -> ok
[demo] ROTATESTATE  seeded-bug runs=100 errors= 26 outcomes={"aborted": 39, "succeeded": 35} errors_seen={"list index out of range": 26} -> ok
[demo] FIND_PERSON  seeded-bug runs=100 errors= 42 outcomes={"succeeded": 58} errors_seen={"failed": 42} -> ok
[demo] ASK_TO_SEAT  seeded-bug runs=100 errors=100 outcomes={} errors_seen={"list index out of range": 100} -> ok
[demo] RESULT: PASS
```

Second run: ROTATESTATE 26 errors, FIND_PERSON 39, ASK_TO_SEAT 100, clean states 0; PASS.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/rdelgadov__fuzz_testing.git
cd rdelgadov__fuzz_testing
docker build --progress=plain -t osrr/rdelgadov__fuzz_testing:demo .
docker run --rm -e ROS_DOMAIN_ID=31 osrr/rdelgadov__fuzz_testing:demo
# keep the JSON report:
docker run --rm -e FUZZ_REPORT_DIR=/report -v <dir>:/report osrr/rdelgadov__fuzz_testing:demo
```

(`<dir>` must be writable by the container user, uid 1000.) CPU only; no GPU or data download needed.

## Limitations / notes

- The paper's subject behaviors (Bender robot, robot_skills, RoboCup@Home tasks) and its expert-panel evaluation
  are not released, so the paper's bug counts and categories cannot be compared. The demo behavior and its bugs were
  written for this replication; they show that the fuzzer finds data-handling bugs, not the paper's numbers.
- The README says a small example behavior is included, but it is not in the repository.
- The rosparam fuzzing thread (`start_fuzzing_params`) is broken upstream (TypeError, undefined `params`).
- `specific_grammar_fuzzer` uses `eval` on generated terms (upstream design). Generated digits are 1-9 only, so
  0 and values such as 10 or 105 never occur.
- The paper was identified from the author name, the README and a web search (see Summary); confidence is high.
