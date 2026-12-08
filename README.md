# CSE180 Warehouse Search

ROS 2 Jazzy project for the MRTP TurtleBot 4 warehouse simulation. The Python
detector supplies time-stamped person boxes. The C++ search node localizes
and tracks the people in `map`, publishes RViz markers, and optionally runs
the warehouse survey and returns to the pose saved at startup.

- [System exploration](docs/system_exploration.md)
- [Final and provisional search planning](docs/search_planning.md)
- [Detector setup and interface](docs/detector_implementation.md)
- [Runtime profiling and search profiles](docs/runtime_optimization.md)
- [Demo optimized profile and external-world commands](docs/demo_optimized.md)
- [Detector experiments and handoff](docs/detector_evaluation.md)
- [Search implementation](docs/search_implementation.md)
- [Search validation](docs/search_evaluation.md)
- [Randomized population and evaluation](docs/randomized_testing.md)
- [Final report](docs/final_report.md)

## Set up and build inside the MRTP container

Use the container running the warehouse and source the installed MRTP
workspace as an underlay. On the host, list running containers with
`docker ps` and enter the MRTP container with `docker exec -it CONTAINER bash`,
using the ID or name of the warehouse container. The commands below assume
the course Docker mount is `/MRTP`. Use the same container-side mount path
and MRTP image when recreating the container. If the course underlay is
elsewhere, set `MRTP_INSTALL` to its install directory.

~~~bash
cd /MRTP/CSE180/src/CSE180_project
bash tools/warehouse.sh setup
bash tools/warehouse.sh build
bash tools/warehouse.sh test
~~~

Setup keeps the Python environment, pip and Ultralytics caches,
verified YOLO11n checkpoint, and build overlay under the bind-mounted
`.cse180-runtime/`. Git ignores that directory and `COLCON_IGNORE` prevents
ROS package discovery there. The environment and overlay are separated by
architecture and Python ABI. The first setup downloads dependencies and the
checkpoint. Later runs check and reuse them. Preserve the mount path when
reusing an overlay because venv entry points and CMake store absolute paths.
If the image or mount path changes, regenerate the affected venv and overlay
and keep the verified checkpoint. Each partner can run setup independently.

For a one-time migration from the previously tested container, seed setup
with the matching venv and checkpoint. Setup creates a new venv at its
persistent path and copies the installed Python packages. Build generates
new entry points and CMake metadata at the new path.

~~~bash
CSE180_SEED_VENV=/tmp/cse180-detector-venv \
CSE180_SEED_MODEL="$HOME/.cache/cse180-detector/yolo11n.pt" \
  bash tools/warehouse.sh setup
bash tools/warehouse.sh build
~~~

To verify reuse after recreating a container, run `setup` again from the
same bind mount, then launch against the course simulation. A disposable,
offline startup check can run alongside the active warehouse. Substitute
the host checkout and the existing workshop image or image ID.

~~~bash
docker run --rm --network none -e ROS_DOMAIN_ID=73 \
  --mount type=bind,source=/absolute/path/to/MRTP,target=/MRTP \
  -w /MRTP/CSE180/src/CSE180_project IMAGE \
  bash -lc 'bash tools/warehouse.sh setup &&
    timeout --foreground -s INT -k 6s 16s bash tools/warehouse.sh demo'
~~~

Both nodes should start, and search should wait for Nav2 in the isolated
container. Exit status 124 is expected from the timeout. Use
`timeout --foreground` for scripted launch checks so only the ROS launch
process receives the stop signal and it can forward shutdown to its nodes.

## Run and demonstrate

If the course simulation is already running, use that instance. For a
fresh setup, run the course launch once in a separate container terminal
from the project directory.

~~~bash
bash tools/warehouse.sh sim
~~~

To check perception without moving the robot, run the next two commands
in separate container terminals from the project directory.
The first command is also the standalone detector configuration.

~~~bash
bash tools/warehouse.sh detector
~~~

~~~bash
bash tools/warehouse.sh perception
~~~

Stop both project launches before running the combined launch and stop
teleoperation or other goal publishers. The demo uses the first two stops
of the geometry-based plan and returns to the live start. It demonstrates
driving, spins, observation dwell, and return. The demo does not guarantee
a person is visible.

~~~bash
bash tools/warehouse.sh demo
~~~

Run the default 39-stop route and save its output for evaluation.

~~~bash
mkdir -p .cse180-runtime/runs
bash tools/warehouse.sh full 2>&1 | tee ".cse180-runtime/runs/full-$(date +%Y%m%d-%H%M%S).log"
~~~

Both `demo` and `full` accept `profile:=original`, `profile:=tracking`
(the default), `profile:=refined`, `profile:=experimental`,
`profile:=suppression` and `profile:=suppression_v2` with stationary timing.
Use `profile:=demo_optimized` for the shorter geometry-based survey and
the experimental tracker with geometry checks. See the
[demo report](docs/demo_optimized.md) for coverage, replay and launch commands.
Use `profile:=optimized` for the independent adaptive dwell trial. The
original suppression profile has one completed live run. The updated v2
profile has results from three recorded surveys and controlled tests.
[Replay results and live validation command](docs/search_evaluation.md#follow-up-live-suppression-evaluation)

~~~bash
bash tools/warehouse.sh demo profile:=optimized
~~~

The runtime report gives the measured short-run tradeoffs and commands
for comparing detector, route, and sweep settings. [Runtime report](docs/runtime_optimization.md)

Use Ctrl-C in the search terminal to stop the project launch. For planned
completion, wait for the return and summary before stopping. For an early
stop, let the search cancel its active navigation goal before starting
another controller. Stop the separate simulation with Ctrl-C in its own
terminal when you are done. If using the standalone detector and
perception commands, stop both terminals. The detector wrapper accepts
`publish_annotated:=true` for `/person_detections/image`.

In the warehouse RViz window, set **Fixed Frame** to `map`, add a
**MarkerArray** display on `/found_people`, and set reliability to
**Reliable** and durability to **Transient Local**. Green spheres show
confirmed tracks and amber spheres show tentative tracks. Labels show
track IDs and distinct image counts. The project launch stays alive after
return so RViz can receive the final marker array. To open the provided
map and marker view in RViz, use the installed configuration.

~~~bash
bash tools/warehouse.sh rviz
~~~

For a CLI check in a new container terminal, source Jazzy and read the
transient-local marker array while search is running.

~~~bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /found_people --once --qos-reliability reliable \
  --qos-durability transient_local
~~~

## Evaluate a run

Run the offline parser once the search prints its summary. It also reports
completed stops and the latest counters from an in-progress log. Model origins
are used only by optional offline one-to-one matching. Check live origins
before entering them, or use ground truth exported by the randomized testing
utility.

~~~bash
gz model -m 'Person 1 - Standing' -p
gz model -m 'Person 2 - Walking' -p
python3 tools/evaluate_run.py .cse180-runtime/runs/YOUR_RUN.log \
  --person Standing 1 -1 --person Walking -12 15
~~~

For reproducible randomized populations, dry runs, cleanup/restoration, full
metrics, JSON/CSV output, and comparison plots, see
[Randomized warehouse testing](docs/randomized_testing.md). The shortest safe
preview is:

~~~bash
python3 tools/populate_warehouse.py spawn --count 5 --seed 123 --dry-run
~~~
