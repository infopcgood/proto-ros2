# Complete pipeline check with physical output

Stop the previous LED-output launch with Ctrl+C first. Use the same ROS-sourced
terminal and Python interpreter as your working installation. For the reported
Python 3.14 installation:

```sh
cd ~/proto-ros2
git pull --ff-only
source install/setup.bash
python3.14 src/prootface_pkg/tools/check_pipeline.py --sudo-driver
```

The wrapper loads Prootface from the checkout and the core from ~/prootface.
It uses the ROS installation and the workspace that built the generated
interface_pkg messages and screen_dispatcher_pkg. The copy overlay built with
--packages-select prootface_pkg only supplies that one package. Use --core-root
if the core lives in a different checkout.

If you get `No module named 'interface_pkg'`, check the same Python in the
same terminal after sourcing the workspace with those packages:

```sh
python3.14 -c 'from interface_pkg.msg import Image, OSFData; from screen_dispatcher_pkg.screen_dispatcher import ScreenDispatcherNode; print("ROS dependencies OK")'
```

If that still fails and you have no working workspace with these two packages,
source your ROS base and build just the diagnostic dependencies from ~/proto-ros2
using the same interpreter:

```sh
python3.14 -c 'from colcon_core.command import main; raise SystemExit(main())' build \
  --packages-select interface_pkg screen_dispatcher_pkg \
  --build-base build-prootface-check-deps \
  --install-base install-prootface-check-deps \
  --cmake-args -DPython3_EXECUTABLE="$(command -v python3.14)"
source install-prootface-check-deps/setup.bash
```

Run the import check again before the panel test.

This runs a low-brightness test, with 3 percent brightness by default. Only the
isolated native LED helper may run through sudo; ROS, controller, EGL renderer and
HTTP stay in the original user process. Run from an interactive terminal so sudo can authenticate the helper command
on the controlling terminal. The helper uses the same Python executable and the exact installed
smileds module file discovered by the user process. It imports no ROS modules.
Without --sudo-driver it runs with current permissions and reports access failures.

## Stages

1. Python/core/render dependencies, map dimensions and explicit driver slot count.
2. Existing external /osf_data: valid messages for the selected face. Start your
   normal OpenSeeFace tracker/receiver beforehand to test this live boundary.
3. Driver import in a child, compiled strip query, /dev/mem and /dev/vcio checks,
   and native initialization. Unsupported counts fail before any pixel send.
4. Direct red, green and blue, then one physical strip at a time. This isolates
   electrical/native-driver output from rendering and ROS.
5. The original dispatcher and real AtlasDisplay map/RGB path: a ROS Image passes
   screen-control ownership, request_screen_display and screen_display.
6. Generated OpenSeeFace UDP datagrams pass the actual OSFInput decoder/publisher,
   OSFData subscriber, calibrated causal controller, expression banks, EGL worker,
   dispatcher, mapping and native LED sends. The current model opens, widens and
   rounds while external expression commands change its emotion.
7. The real HTTP performance endpoint, stale-input relaxation, render queue/drop
   counters, atlas changes and output rate.
8. If live OSFData was found, it is relayed into the same tested controller and
   output path for a live movement check. Camera/Hailo inference internals and
   camera-to-photon latency are not claimed by observing OSFData alone.

The ROS diagnostic graph has a private /prootface_check_PID namespace. It does
not take control of your normal dispatcher. No original package is modified.
Known ROS LED-output owners cause the test to stop; other non-ROS GPIO owners
cannot be detected, so stop those before starting. All input/output is generated
for this check except the explicitly identified external live source.

## Physical confirmation

After the colors and the animated face, answer whether you actually saw them.
Successful driver calls do not prove that a physical panel lit up. Without a
human observation the physical stage is UNVERIFIED, even if every send succeeds.
The helper clears an idle display after three seconds and attempts a clear on
normal completion or interruption. A fatal hardware/driver failure can prevent
clearing; the report does not treat a cleanup request as proof of physical state.

The helper receives only validated full-size RGB payloads and narrow driver
operations through private pipes. A native crash does not crash the ROS checker.
Native stderr and fatal stack traces go into native-driver.log. If the helper
exits during startup, the checker shows the failed stage, exit code and recent
stderr in the terminal. Initialization is
performed once, and the same live helper is used by the production AtlasDisplay
adapter during the routed stages. Diagnostic IPC and shared-executor overhead
mean these throughput values are not production benchmarks.

## Locate the start and end of a strip

```sh
python3.14 src/prootface_pkg/tools/check_pipeline.py --sudo-driver --skip-live \
  --strip-ends --pattern-seconds 3
```

After the solid colors, the checker prints each strip number and displays its
first six driver slots in green and its last six in blue. Each strip stays
selected for the configured pattern duration. Compare the dark positions to
the green or blue group. The colors mark electrical order even when the strips
turn or reverse direction on the panel.

## Check whether a strip needs a longer frame

If slots near the end stay dark, select that strip by the number printed by
the strip-end test. For strip 3:

```sh
python3.14 src/prootface_pkg/tools/check_pipeline.py --sudo-driver \
  --probe-strip-tail 3 --pattern-seconds 3
```

This test sends one color pattern to strip 3 after initializing the driver for
156 slots per output. The first six slots are green, the last six of the original
150 are blue, and the six added slots are red. The panel map stays as it was.

- If the missing LEDs light blue, the behavior depends on frame length or
  timing. That does not by itself identify the driver or electrical cause.
- If the missing LEDs light red after the blue group, LEDs on that output are
  responding beyond slot 150. Check the physical strip count and map.
- If the same end stays dark, extending the frame did not solve it. To separate
  a channel-specific output problem from the LED chain, check the data at the
  first dark LED or compare that chain on a verified equivalent output.

## Useful options

```sh
# Tracker not ready: still check generated UDP through the real panel.
python3.14 src/prootface_pkg/tools/check_pipeline.py --sudo-driver --skip-live

# Entire software graph and generated UDP, explicitly without LEDs.
python3.14 src/prootface_pkg/tools/check_pipeline.py --software-only --skip-live --non-interactive
```

--live-topic must be absolute (default /osf_data); --face-id defaults zero.
--profile reads a wearer calibration, but the test uses a private diagnostic copy
and never writes the source profile. --panel-map accepts an actual custom wiring
map; the default is the checked-in single-panel 8 x 150 map at 256x144 per view.
--fps selects held 24/12/6 presentation. --brightness is bounded to 1..10 percent.
--seconds controls the generated face sequence (default 6); --live-seconds
controls each external-input observation window (default 3).

## Report

The terminal names every stage. report.json and any error.log/native-driver.log
are saved under ~/prootface/local/pipeline-check-TIMESTAMP-PID (ignored by Git).
Use --report-dir to choose another private location. No recording or environment
report is uploaded or committed. Send report.json and the relevant error log
when asking for help; there is no need to rerun the full pipeline repeatedly.

Exit code 0 means the requested scope passed (possibly with timing warnings),
1 means a stage failed, and 2 means physical observation is incomplete. Without
--skip-live, missing external tracker data is a failure, but the remaining
generated-input and physical tests still run to isolate the fault. Software-only
mode explicitly skips visible-output claims. JSON results distinguish each case.
