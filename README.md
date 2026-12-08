# Nest coordinates in C++

C++17/Linux port of the Kievit nest-to-camera converter. **Normal execution always
connects a ZeroMQ SUB socket** to `ipc:///tmp/kievit/detections.ipc` and subscribes
to `detection_data` and `status_data`. There is no `--subscribe` flag, offline input
mode, or Python runtime. Your detection module owns the camera and binds the PUB
socket. This program receives detections; it does not open the IDS camera.

## Build with Oslo, Xmake and Nixpkgs

The project follows [Pixy's build layout](https://github.com/termworks/pixy):

| File | Responsibility |
|---|---|
| `xmake.lua` | C++ targets, debug/release builds, tests, package checks; single project version |
| `.make.lua` | Oslo recipes that call the Xmake tasks |
| `flake.nix` | Nixpkgs compiler, libraries, development shell and installable package |
| `flake.lock` | The same pinned Nixpkgs/flake-utils inputs as Pixy |
| `.env.lua` | Oslo directory environment and short command aliases |

Use your installed full Oslo build (with its `make` feature) and Nix with
`nix-command` and `flakes` enabled. All four C++ dependencies come from Nixpkgs:
`opencv4`, `zeromq`, `cppzmq`, and `nlohmann_json`. Xmake finds their installed
pkg-config metadata; it never downloads or builds them through Xrepo.

From the extracted project directory:

```sh
oslo make build
oslo make verify
oslo make calibration
# Fill all null values in calibration.json with your real calibration.
oslo make run --calibration calibration.json
```

`build` and other Xmake recipes enter `nix develop --command xmake ...` when
needed. Inside this project's Nix environment, they run Xmake directly.
The executable always subscribes automatically and emits coordinate JSON lines.
The calibration recipe refuses to overwrite an existing file.

At an interactive Oslo prompt you can use `make build`, `make test`, or `make run`.
From Bash or another shell use the explicit `oslo make ...` form. These are Oslo
recipes, not GNU Make targets. `oslo make` lists all recipes.

To let Oslo load the project's development environment when entering it:

```sh
oslo direnv allow
```

The `.env.lua` adds `build/` to PATH and defines `_b`, `_t`, `_v`, `_r` aliases.
The flake exports its compiler paths and environment marker as attributes, so
Oslo can load them without executing a shell hook. This directory-environment
step is optional: recipes can invoke `nix develop` themselves.

Build or install the Nix package:

```sh
oslo make nix-build       # result/bin/nest_to_camera
oslo make nix-check       # evaluate the flake and build/run its checks
oslo make install         # install this package in your Nix profile
```

Equivalent Nix commands are `nix build .#nest_to_camera`, `nix flake check`, and
`nix profile install .#nest_to_camera`. You can also run it directly:

```sh
nix run .#nest_to_camera -- --calibration calibration.json
```

When adding these files to a Git repository, stage the new build and source files
before `nix build`; Git-backed flakes only include tracked/staged files. Keep your
local measured calibration untracked; it is excluded from the Nix source package.
The lockfile is included and must be committed. The initial Nixpkgs revision is
`4c1018dae018162ec878d42fec712642d214fdfa`, matching the inspected Pixy flake.
The flake advertises the same Bresilla cache as Pixy; normal Nix trust settings apply.

For direct Xmake use:

```sh
nix develop --command xmake nest-build
nix develop --command xmake release-build
nix develop --command xmake nest-test
nix develop --command xmake run nest_to_camera --calibration calibration.json
```

Stable output paths are `build/nest_to_camera` and `build/test_geometry`.
The Nix derivation calls Xmake for the build and executes the same test binary in
its check phase. It installs the program and example calibration/documentation.
The resulting package retains the Nix store references for its runtime libraries.
Both `x86_64-linux` and `aarch64-linux` outputs are declared for native builds.

## Subscriber options

```text
--calibration PATH      Default: calibration.json
--endpoint URI         Default: ipc:///tmp/kievit/detections.ipc
--anchor NAME          center (default) or bottom-center
--max-age-s SECONDS    Default: 1.0; choose for your latency requirements
--write-template PATH Setup only: create a template without overwriting an existing file, then exit
--help                Show usage
```

`oslo make run` forwards calibration, endpoint, anchor and max-age parameters to
the program. A direct `./build/nest_to_camera` launch uses `calibration.json` in
the current directory. Diagnostics go to stderr; JSON output goes to stdout.
Stop with Ctrl+C. Your existing calibration from the earlier version is compatible.

The IPC directory must already exist and be accessible to both processes. Either
process can start first; ZeroMQ reconnects. A successful `connect()` does not mean
the producer is present: the subscriber waits for status 100 before producing
coordinates. No IDS SDK is needed in this subscriber.

## Calibration and coordinate conventions

All lengths are in **metres**, all angles in **degrees**, intrinsics in **pixels**.
The placeholder values are deliberately null: the program refuses to use them.
The camera model does not determine your lens calibration or mounting pose.

| Field | Meaning |
|---|---|
| `camera_id` | Camera whose messages this instance accepts |
| `image_size` | `[width,height]` of the calibrated detector frame |
| `K` | `[[fx,0,cx],[0,fy,cy],[0,0,1]]` |
| `distortion` | OpenCV pinhole coefficients; 4, 5, 8, 12 or 14 values, or `[]` for zero distortion |
| `pose.position_m` | Camera optical centre `[x,y,z]` in the machine frame |
| `pose.pitch_down_deg` | 0 = horizontal forward, 90 = straight down |
| `pose.yaw_deg` | Counterclockwise about machine +Z; 0 = forward, 90 = left |
| `pose.roll_deg` | Right-hand rotation about camera +Z after yaw/pitch |
| `ground_plane.normal` | Ground-plane normal in machine coordinates |
| `ground_plane.d_m` | Plane constant in `normal dot point + d_m = 0`; use a unit normal for a direct distance interpretation |

Camera axes: **X right, Y down, Z forward** along the optical axis.
Machine axes: **X forward, Y left, Z up**.
At zero yaw/pitch/roll the camera faces forward, its image-right points
machine-right and its image-down points downward.

For level ground at machine Z=0, use `normal=[0,0,1]`, `d_m=0`.
Then the camera's `position_m[2]` is its height above ground. Set the other two
position coordinates to its measured mounting offsets from your machine origin.
Yaw and roll of zero are assumptions in the template; change them if required.
The camera and plane must be expressed in the same frame and represent the pose
at exposure time. A fixed calibration assumes that mounting/ground relationship
remains fixed.

Alternatively, replace the entire `pose` object with a 4x4 `T_machine_camera`:

```text
p_machine = R_machine_camera * p_camera + t_machine_camera
```

The last row must be `[0,0,0,1]`, and rotation must be a proper rotation matrix.
OpenCV `solvePnP` returns the reverse direction if the supplied object points
are in the machine frame; invert that transform before using it here.

The supplied PDF examples use 4096x2160; the IDS product page lists 4112x2176.
The template uses the protocol example size only. Set the actual size you use,
and supply intrinsics calibrated for that exact crop/resize/binning/flip.
Size mismatches are rejected rather than silently rescaling. If pixels are
already rectified, use the rectified camera matrix and empty/zero distortion.
Fisheye calibration is not supported by this pinhole implementation.

## Conversion and output

For each box, use its centre (or bottom-centre if requested), undistort the pixel,
construct a camera ray, rotate it into the machine frame, and intersect it with
the configured ground plane. The result is reported in **both** frames.

For a synthetic camera at `[0,0,2]`, with yaw/roll 0 and pitch 45 degrees down,
the principal-point ray returns:

```json
{
  "point_camera_m": [0.0, 0.0, 2.8284271247461903],
  "point_machine_m": [2.0, 0.0, 0.0],
  "range_m": 2.8284271247461903,
  "valid": true
}
```

Each `nest_coordinates` output contains the unchanged input `header`, the
anchor, metre units, detection count and a `detections` array. Every detection
retains its class, confidence and bbox, and adds `pixel_uv`, `ray_camera_unit`,
`point_camera_m`, `point_machine_m`, `range_m`, `valid` and `reason`.
Rays parallel to the plane or intersecting behind the camera have `valid=false`,
null coordinates and a reason. Empty detection frames are emitted as empty arrays.

Coordinates are at **exposure time**, not compensated for subsequent vehicle
motion. Integer nanosecond timestamps remain uint64 and retain their precision.
The box anchor is an estimate of the nest's ground location, not a measured 3D
keypoint. Ground unevenness and changing camera pitch/height affect accuracy.

## Protocol handling

- Receives exactly two multipart parts: topic and UTF-8 JSON.
- Validates both topics, header fields, camera, resolution, counts and bbox bounds.
- Uses `RCVHWM=3`, drains queued traffic, and keeps the detection with the latest
  capture timestamp within that drain. No `ZMQ_CONFLATE` with multipart.
- Waits for status 100; any other status disables conversion until a later 100.
- Uses Linux `CLOCK_MONOTONIC`, matching `capture_monotonic` from the protocol.
- Rejects frames older than `--max-age-s` and timestamps in the future.
- Emits a fault after 2 seconds without a valid message; requires a new OK status
  after this communication timeout. A detection also counts as liveness.
- Rejects whole malformed messages, logs and counts them, and requires a new OK
  status. Fault records contain `topic=converter_fault`, `reason`, and a cumulative
  `rejected_messages` count. Identical consecutive fault reasons are suppressed.
- Bounds a drain to 10,000 messages to avoid starving timeout/signal checks; that
  batch is discarded if the bound is reached. The maximum incoming part size is
  1 MiB, comfortably above the protocol's 100-detection JSON messages.

A small HWM bounds buffering; it does **not** guarantee the oldest message is
always dropped. Draining and exposure-age checks are still needed.

Outputs are JSON lines on stdout, not a second PUB socket. This is a coordinate
converter: it does not implement tracking, motion compensation or machine
actuation. Consumers must handle fault outputs and validate their own detection
freshness; heartbeats can remain live without a new detection frame.

## Tests

`oslo make test` builds and runs `test_geometry`, which tests geometry/axes, lens distortion (all supported coefficient
lengths), tilted planes, matrix extrinsics, invalid rays/calibration, bbox and
message validation, exact uint64 timestamps, health/recovery/timeout handling,
and actual ZeroMQ multipart transfers using in-process sockets. The executable
used in production has no test/demo mode and always subscribes on normal launch.
Tests use synthetic data, not your actual camera calibration.

Validation of this build setup: `oslo make verify` passed using Oslo 0.8.2,
Xmake 2.9.9 and local Linux development libraries. Recipe defaults, argument
forwarding (including paths with spaces) and the `nix develop` fallback were
also checked. `nix flake check --no-build --all-systems` evaluated both Linux
architectures successfully. A complete sandboxed Nix build and connection to
your real detector have not been tested here.

## References

- [Pixy Xmake tasks](https://github.com/termworks/pixy/blob/main/xmake.lua), [Oslo recipes](https://github.com/termworks/pixy/blob/main/.make.lua), and [Nix flake](https://github.com/termworks/pixy/blob/main/flake.nix), inspected 6 December 2026.
- [Oslo build recipes](https://github.com/termworks/oslo/blob/main/docs/features/build-recipes.md) and [directory environments](https://github.com/termworks/oslo/blob/main/docs/features/directory-environments.md).

- Supplied `20260928_CommunicationProtocol.pdf`, Kievit protocol v1.0 (28 Sep 2026).
- [IDS U3-3290SE Rev.1.2](https://en.ids-imaging.com/store/u3-3290se-rev-1-2.html)
- [OpenCV calibration/projection](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
- [cppzmq](https://github.com/zeromq/cppzmq)
- [ZeroMQ socket options](https://libzmq.readthedocs.io/en/latest/zmq_setsockopt.html)
