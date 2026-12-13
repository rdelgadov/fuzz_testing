# fuzz_testing (Delgado, Campusano, Bergel, "Fuzz Testing in Behavior-Based Robotics", ICRA 2021):
# grammar-based fuzzer for SMACH behaviors, Python 2 + ROS 1 Melodic.
#
# Build:  docker build -t osrr/rdelgadov__fuzz_testing:demo .
# Run:    docker run --rm -e ROS_DOMAIN_ID=31 osrr/rdelgadov__fuzz_testing:demo
#
# The default command starts a roscore, runs the upstream test_fuzzing.py driver
# (100 fuzzed userdata per state, configuration/config.json) on an example SMACH
# behavior with three seeded bugs (docker/demo/fuzz_demo/demo_behavior.py), and
# checks that the per-state JSON report flags exactly the buggy states.
# Ends with "[demo] RESULT: PASS|FAIL". Set FUZZ_REPORT_DIR (and mount it) to keep the report.
FROM ros:melodic-ros-base-bionic

# Melodic is EOL: the base image already points at snapshots.ros.org/melodic/final.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ros-melodic-smach ros-melodic-smach-ros \
    && rm -rf /var/lib/apt/lists/*

COPY fuzzer.py test_fuzzing.py README.md /opt/fuzz_testing/
COPY configuration/config.json /opt/fuzz_demo/configuration/config.json
COPY docker/demo/fuzz_demo/ /opt/fuzz_demo/
COPY docker/demo/run_demo.py docker/demo/run_demo.bash /opt/fuzz_demo_tools/

RUN useradd -m -s /bin/bash fuzz
USER fuzz
WORKDIR /home/fuzz
CMD ["/opt/fuzz_demo_tools/run_demo.bash"]
