# Working instructions

- Preserve existing nodes and display ownership unless a task changes them.
- User boundary: do not modify existing packages. The only permitted extensions
  are adding parameters in param_server_pkg and adding new interface definitions
  in interface_pkg; do not rewrite their existing behavior or definitions.
- Keep all Prootface adapters, optional input/display nodes and tests inside the
  new prootface_pkg. Do not add files or dependencies to existing packages.
- Prootface integration uses the existing OSF receiver, continuous calibrated
  animation, a headless EGL renderer and one synchronized left/right atlas.
- Private character assets, textures, compiled meshes and source-specific import
  settings must never enter this public repository or CI artifacts.
- Keep input/control at 24 Hz; presentation may hold poses at 24/12/6 fps.
  Use monotonic freshness and a latest-only render handoff. No future phonemes.
- Existing single-image backends remain available. The dense WS atlas backend
  requires the actual LED map and a matching driver strip count; do not invent
  panel density, geometry, strip counts or wiring for the user.
- Source-only/mocked tests are not ROS execution. Exercise the real messages,
  dispatcher and node under ROS Jazzy CI; distinguish desktop Mesa results from
  CM4 and physical LED measurements.
- Update integration docs/status at milestones and publish using expected head
  SHAs. Never force-push over concurrent changes.

- Expression commands use the existing FacialExpression interface. Follow face
  is opt-in and follows sustained visible tracking cues through the same core.
  Keep speech independent of bank selection and preserve manual selections
  during tracking loss. Leave the original ROS interfaces and packages intact.

- Performance diagnostics and native pose replay belong in prootface_pkg. Keep
  software stage timing distinct from photon latency. The core's intentionally
  published assets/current model may be referenced externally; never copy private
  source archives or wearer recordings into this repository. Combined panel maps
  must follow explicit driver order and actual counts, never a guessed split.

- The single-panel preset uses the checked-in full id.txt: 8 x 150 ordered slots,
  explicit mirrored columns, anatomical left view and 256x144 virtual dimensions.
  Keep its shipped map equal to conversion of those public inputs. Diagnose core
  import failures using the actual node interpreter; never change the ROS ABI
  merely to hide a stale or shadowed Python package.

- The full-pipeline diagnostic uses a private ROS namespace and isolated native
  helper. Keep driver-only elevation explicit, validate native buffer sizes and
  never infer visible LEDs from successful API calls. The normal renderer/ROS
  process must retain its user account. Reports and observations stay private.
