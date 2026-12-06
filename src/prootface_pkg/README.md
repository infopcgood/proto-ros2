# Continuous Prootface ROS pipeline

This package consumes the existing `osf_data`, applies the Prootface wearer
profile and causal controller, and renders a synchronized two-view BGR atlas.
It uses the existing screen-control service and dispatcher. All Prootface input,
preview and atlas-output adapters live inside this new package. Existing packages
retain their pre-integration code and original entry points.

[ROS API reference](API.md) lists topics, payload fields, read-only startup
parameters, launch arguments, ownership and the LED mapping API.

## Whole pipeline and physical panel test

[PIPELINE_CHECK.md](PIPELINE_CHECK.md) provides a single script covering live
OSFData availability, generated UDP, the current renderer, dispatcher, mapping
and real low-brightness LEDs. It runs directly from the checkout and can elevate
only an isolated LED helper. Physical success requires your observation.

## Single-panel setup

For one panel using the checked-in id.txt, use the included preset. It samples the
anatomical left view into the original 1,200 slots (8 strips x 150 LEDs) and applies
the documented column reflection. The fixed virtual view is 256x144. This uses
the existing recorded wiring order, not a split or an invented two-panel map.

Stop the previous launch with Ctrl+C first. In a terminal where your existing
ROS installation is sourced, update both checkouts and rebuild only this package.
For the reported Python 3.14 node:

```sh
cd ~/prootface
git pull --ff-only
cd ~/proto-ros2
git pull --ff-only
python3.14 -c 'from colcon_core.command import main; raise SystemExit(main())' build --packages-select prootface_pkg --build-base build-prootface-copy --install-base install-prootface-copy
source install-prootface-copy/setup.bash
ros2 launch prootface_pkg single_panel.launch.py
```

The preset explicitly selects ~/prootface for its child processes using
PROOTFACE_CORE_ROOT and PYTHONPATH;
override core_root:=/your/core/checkout if it lives elsewhere. This selects the
current pure-Python core after Python site initialization, so a stale editable
install cannot take priority. The ROS interpreter and compiled ABI are preserved.
The reported ModuleNotFoundError for prootface.demo means that the node interpreter resolved
an outdated/shadowed core or a different environment from the updated checkout.
The preset fixes that selection without switching the Python ABI used by rclpy. For another node interpreter, use that exact interpreter for the rebuild instead
of python3.14. A permanent editable install belongs in its ROS-compatible Python
environment; system-wide pip installation is not required for the command above.

The preset defaults to core_root=~/prootface, replay, WS output, 8 driver strips and the installed map;
no map path is needed. The driver must use the original 8 x 150 configuration.
Only one smileds output process should run. Use backend:=none to test without
LEDs, backend:=opencv for a desktop window, input_mode:=live for OpenSeeFace, and
start_dispatcher:=false when intentionally reusing an existing dispatcher.
The existing face.launch.py and explicit custom/two-panel-map path remain available.

The installed map is config/single-panel-256x144.json. It is reproducible with
prootface_pkg.panel_map from the original id.txt, the published panel-layout.json,
left-grid mirrored, 150 LEDs per strip, 8 strips, and a 256x144 virtual view.

## Current model and CM4 measurements

After updating the core checkout and restarting a live face node, let it follow
sustained smiles and frowns from the existing OpenSeeFace stream:

```sh
ros2 topic pub --once /facial_expression interface_pkg/msg/FacialExpression \
  "{type: emotion, expression: auto, override_time: 0.0}"
```

An explicit expression command takes over until you send auto again. The choice
uses the existing topic and authored expression banks. Live tracking, mouth
articulation and blinks share the same controller as before.

Update both repositories and install the core from its checkout as below. The face
node now defaults to prootface/assets/current, including its matching style.
A custom character path still overrides that default. Native replay does not
need OpenSeeFace or a browser:

```sh
ros2 launch prootface_pkg face.launch.py input_mode:=replay backend:=none start_receiver:=false
ros2 topic echo /prootface/performance --once
```

This runs the causal renderer and existing dispatcher. To drive both panels
through the same CM4, select the WS adapter and your actual combined wiring map:

```sh
ros2 launch prootface_pkg face.launch.py input_mode:=replay backend:=ws \
  panel_map:=/absolute/path/to/two-panel-map.json driver_strips:=ACTUAL_DRIVER_STRIP_COUNT
ros2 topic echo /prootface/display_performance --once
```

Replace ACTUAL_DRIVER_STRIP_COUNT with the installed driver's value. The map must
cover all physical output slots across both sides. After validating replay,
change input_mode:=live. If the existing receiver is already running, add
start_receiver:=false. If the existing dispatcher is running, add
start_dispatcher:=false. Keep only one smileds output process active; leave the
legacy face producer stopped while Prootface owns the screen. All existing
packages and their entry points remain unchanged.

The controller remains 24 Hz. Native timings separate deformation, draw/readback,
display placement, queue waits, packing/publishing and pose age. The WS report
separates map sampling, leds_set and leds_send and reports delivered/sent rates.
The face report is also at http://127.0.0.1:8080/api/performance. Read the core
[measurement guide](https://github.com/infopcgood/prootface/blob/master/docs/PERFORMANCE.md)
for browser-vs-server diagnosis, native benchmarks and the limits of each timing.

## Install

Use the same Python ABI/environment as rclpy. For WS hardware, that environment
must also provide the installed smileds driver. A venv needs system site packages
(or equivalent access to the ROS Python packages).

On a Mesa-based Debian/Ubuntu system:

```sh
sudo apt install libegl1 libgles2 libgl1-mesa-dri python3-numpy python3-pil python3-opencv python3-venv
```

Install the separate public core checkout. It includes the authorized current
runtime model; original source archives and wearer recordings remain private:

```sh
python3 -m venv --system-site-packages ~/prootface-venv
source ~/prootface-venv/bin/activate
python -m pip install -e "$HOME/prootface[render]"
```

Source the ROS Jazzy installation appropriate to the machine, then build:

```sh
cd ~/proto-ros2
python -c 'from colcon_core.command import main; raise SystemExit(main())' build --symlink-install --packages-select interface_pkg screen_dispatcher_pkg prootface_pkg
source install/setup.bash
```

Invoking colcon through the active Python is deliberate: generated node entry
points must use the environment containing the core and optional driver. A
system-installed `colcon` executable can otherwise retain a system-Python
shebang even while a venv is activated.

The core dependency is pinned in the integration workflow. EGL can select a
software Mesa renderer on a host without a GPU; the node logs the actual driver.
Check that log before drawing conclusions about on-device performance.

## Start with a desktop preview

```sh
ros2 launch prootface_pkg face.launch.py \
  character:=/path/to/custom/character.json \
  profile:=/path/to/private/calibration.json \
  backend:=opencv
```

The character requires a matching PNG texture sidecar. OpenSeeFace sends to
127.0.0.1:11573 by default. This launch starts the optional Prootface-owned UDP input adapter; do not also
start the standalone Prootface UDP server. If your existing receiver already runs, pass
`start_receiver:=false`. The legacy PNG face node must not run and reclaim
screen ownership during this launch.

The calibration UI is http://127.0.0.1:8080. Use its five capture stages and save
the wearer profile. UI commands and ROS input share one Application state.
`web_port:=-1` disables HTTP. A remote operator can tunnel the loopback port;
changing `web_host` is an explicit deployment choice.

The controller stays at 24 Hz. Use `presentation_fps:=12` or `6` to hold display
poses longer. Default virtual per-side dimensions are 256x144; these are render
canvas dimensions, not a statement about physical LED count or panel geometry.
The atlas is twice the side width. Use `side_width` and `side_height` arguments
to change it. `backend:=none` runs the full publisher without a window or driver.

input_mode selects live (default), demo (scripted controls) or replay (pose file).
replay_path overrides the default poses.json next to the character. Replay does
not start the optional UDP adapter. The bundled style loads automatically when
using the bundled character. start_dispatcher=false reuses an existing dispatcher.

Other launch arguments: `style` (optional JSON of supported style parameters),
`udp_host`, `udp_port`, `egl_platform` (`auto`, `surfaceless`, `default`), `web_host`
and `web_port`. Use `face_id` to select a tracked face (default zero), and
`input_topic` to select another OSFData topic if the receiver is remapped.

## External expression buttons

The face node subscribes to facial_expression using the existing FacialExpression
message. Buttons select a latched expression; OpenSeeFace continues driving
speech. No emotion inference is performed.

```sh
ros2 topic pub --once /facial_expression interface_pkg/msg/FacialExpression \
  '{type: emotion, expression: angry, override_time: 0.0}'
```

Available names depend on the compiled character: neutral, happy, angry, sad and
unamused. type=emotion (or face) selects both eye/mouth banks; type=eyes or mouth
selects one independently. Zero override_time latches until another command or
restart. A positive duration temporarily overrides the latched choice and then
returns. Repeated identical commands do not extend the hold. idle and smile are
aliases for neutral and happy; other legacy PNG/phoneme names are not guessed.

Launch arguments expression_topic (default facial_expression) and
expression_transition (default 0.2 seconds, range 0–2) configure this new node.
Transitions run at 24 Hz while speech continues, with contact and full blinks
retaining priority. Tracking loss closes the mouth while preserving the chosen
expression. Older compiled characters support neutral only and reject missing
banks; install a newly compiled private character pair for the added poses.
HTTP buttons can alternatively POST {"expression":"angry"} to /api/expression.

## Dense WS hardware

```sh
ros2 launch prootface_pkg face.launch.py \
  character:=/path/to/private/character.json \
  backend:=ws panel_map:=/path/to/measured-panel-map.json \
  side_width:=256 side_height:=144 driver_strips:=8
```

Provide the actual measured map. No physical map is bundled. Its JSON schema:

| Key | Meaning |
| --- | --- |
| schema | 1 |
| side_width / side_height | Virtual pixels in one anatomical view |
| leds_per_strip | Slots per strip, matching the driver initialization |
| num_strips | Must match `driver_strips` and the installed driver build |
| pixels | Exactly leds_per_strip × num_strips entries in physical output order |

Each entry is `["left", x, y]`, `["right", x, y]`, or `null` for an unused/black
slot. Coordinates are integer pixels within one side, with top-left origin.
Entries run strip-major then LED index. Encode physical rotation, wiring order
and orientation in the map. Do not mirror a side again: the renderer has already
produced its anatomical view. BGR-to-RGB conversion happens once in this backend.

The current smileds API initializes LEDs-per-strip and brightness but does not
expose a dynamic strip-count argument. `driver_strips` describes the installed
driver build; it does not reconfigure that build. A mismatch is rejected.
Brightness remains a driver-specific integer; the existing default is retained.
Frames with wrong dimensions, payload length or an extra flip flag are rejected.
The backend clears stale output and clears on shutdown.

## Package boundaries

The original osf_receiver_pkg, proto_panel_display_pkg, opencv2_display_pkg and
param_server_pkg are restored to commit 6110aa90568b796e18188dd3104e273d1e30c9f0.
All pre-existing package trees match that revision. Prootface-specific executables
are installed only by prootface_pkg: prootface, osf_input, atlas_display and
preview_display. The launch does not start or reconfigure the legacy parameter
server or display backends. Preview dimensions are local parameters.

An existing OSFData publisher can be reused with start_receiver:=false. The
udp_host/udp_port arguments apply only to our optional input adapter; they do not
change the original receiver. Existing receiver behavior is preserved. Datagram
validation, multi-face delivery and clean socket shutdown described by this
package belong to its own optional input adapter.

Future changes to existing packages are limited to adding parameters in
param_server_pkg and adding new interface definitions in interface_pkg. Other
existing package code, dependencies and interfaces must stay unchanged.

## Ownership, scheduling and failure behavior

The face node asks for control once on startup using its fully qualified name.
It publishes that sender on `request_screen_display`; the existing dispatcher
filters producers and forwards selected frames to `screen_display`. Switching
ownership to another producer is respected. The current dispatcher has no timed
ownership lease or automatic crash failover.

Input queues retain one multi-face datagram before filtering by face ID.
The input callback retains valid selected-face measurements and latches contact.
The steady 24 Hz controller runs independently of rendering. EGL belongs to a
worker thread with at most one pending pose and one completed frame. Newer poses
replace queued older ones; completed frames older than 250 ms are discarded.
Tracking loss clears queued contact and eases the character toward rest. A renderer failure is surfaced
instead of silently replaying old frames.

The legacy `facial_expression` named-PNG command interface is not mapped to
continuous articulation. Manual/demo controls remain available through the shared
UI. OpenSeeFace/Hailo startup and model deployment stay upstream of this package.

## Validation

The integration workflow builds real interface messages and three ROS packages
under Jazzy. It runs core/LED-map tests, then a UDP-to-ROS-to-EGL-to-dispatcher test
with recorded driver bytes and a real installed-launch smoke test. Calibration
HTTP, profile saving, ownership changes, malformed datagrams and multi-face input
are included. Fixtures are original synthetic geometry; no private character or
recording is uploaded. The driver is a stub in CI, so physical output is not claimed.

```sh
python3 -m unittest discover -s src/prootface_pkg/test -v
```

Actual camera placement, wearer calibration, CM4 latency and physical LEDs still
require device testing with the actual map and installed driver.

## Build a combined map from existing ordered coordinates

The legacy id.txt contains 1,200 ordered positions for one complete panel, not
half of a two-panel display. Do not split its 50-column layout into two faces.
The new converter preserves the supplied physical order and applies the same
fixed fit as the browser review. It never determines wiring from an image.

For a driver whose slots run through one whole panel and then the other, supply
each panel's real ordered id file in that order (the example's left-grid flag
matches the repository's legacy id.txt):

```sh
python3 -m prootface_pkg.panel_map \
  --layout "$HOME/prootface/assets/current/panel-layout.json" \
  --panel left:/absolute/path/to/left-id.txt --left-grid mirrored \
  --panel right:/absolute/path/to/right-id.txt --right-grid canonical \
  --strips ACTUAL_DRIVER_STRIP_COUNT --leds-per-strip ACTUAL_LEDS_PER_STRIP \
  --side-width 256 --side-height 144 --output "$HOME/prootface/local/two-panel-map.json"
```

The checked-in legacy id.txt's columns are reflected relative to the supplied
fabrication layout; --left-grid mirrored maps all its 1,200 sites. The default
left-grid canonical is for coordinates already using the fabrication direction.

Use right-grid=canonical when right-id uses the fabrication layout's column
coordinates; use mirrored when its physical grid columns are reflected.
This choice is required, not inferred. The anatomical right atlas is already
rendered independently; the converter accounts for its view once.

For interleaved/shared driver strips, use --wiring ordered-slots.json instead of
--panel. That file is an array of ["left",column,row], ["right",column,row] or
null in actual strip-major/LED-index order. A null is an unused/black slot.
Both forms validate every populated lattice coordinate and require the combined
slot count to equal strips times LEDs-per-strip. These values describe the
installed driver build; the converter does not reconfigure it.

If changing virtual render size, rebuild the map with the matching dimensions.
For a different LED density or mounting fit, supply its measured layout first.
The fabrication layout is not a physical wiring-order specification.

## Native LED crashes and GPU device permissions

An atlas_display exit code of -11 is a native segmentation fault. A successful
screen-control grant does not establish that the LED backend is alive. GPU EGL
permission errors are separate: a renderer reporting llvmpipe is using software.

The WS adapter now checks that /dev/mem can be opened read/write and /dev/vcio can
be opened before invoking the upstream SMI driver. It logs import, compiled strip
count, native initialization and readiness stages, with Python fatal-stack
reporting enabled. Where leds_num_strips exists, the installed driver's count
must match the map before initialization. A False initialization result fails
without calling leds_clear on an uninitialized driver. WS backend exit shuts down
this launch's face pipeline, rather than leaving an invisible renderer running.

After updating/rebuilding the package, this command only inspects the environment;
it does not import smileds, initialize hardware, map registers or send LED data:

```sh
ros2 run prootface_pkg driver_check
```

--query-driver explicitly imports the module and queries its compiled strip
count. --initialize explicitly checks device access, imports/initializes the
native driver and clears it. Each step is flushed to the terminal before native
calls, so a remaining fault identifies its stage. These options are intended for
a powered, available device with one hardware owner.

The upstream SMI driver maps raw peripheral memory and uses the VideoCore
mailbox. Its mapping failure handler can print and continue into invalid memory,
so access failures may appear as a segmentation fault. GPIO membership alone
does not establish raw-memory access. Establish the actual device ownership and
capabilities; keep any needed privilege limited to the LED backend, not the
entire ROS pipeline or Python installation.

For GPU permission errors, inspect id and ls -l /dev/dri/renderD128 /dev/dri/card0.
On systems where those nodes belong to render/video, add the operating user to
the corresponding groups and start a new login session. Verify that Offscreen
graphics reports hardware rendering afterward. These GPU groups do not solve
SMI /dev/mem access or native-driver compatibility.

check_smi_devices defaults true. Set false only for an explicitly compatible
custom driver with different device access, or recording test drivers. It is not
a remedy for failed permissions on the standard SMI driver.

Source: https://github.com/mayhem/smi_leds (python/libsmi_leds.c and
smi_leds/rpi_dma_utils.c). The public CI uses recording drivers, with hardware
device checks explicitly disabled; physical access still requires device testing.
