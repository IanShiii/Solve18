# Solve18

Solve18 is a physical 5×5×5 Rubik’s Cube solver for Carnegie Mellon University’s Build18 2027 ECE hackathon. Two cameras view opposite corners. A visitor scans the cube, reviews the detected state, optionally previews the solution in Foxglove, then confirms physical execution. Verify the result with a fresh scan.

## Keep AGENTS.md current

Before finishing each task, check whether your changes make any part of this guide inaccurate or incomplete. If they do, update the affected sections in the same change. Leave the file alone when the guidance still applies.

- Keep package responsibilities, ROS interfaces, cube conventions, launch commands, deployment instructions and hardware assumptions aligned with the project.
- Verify names and commands against the source, manifests, launch files and tests. Clearly distinguish planned features from implemented behavior and untested hardware settings from measured values.
- Replace obsolete guidance in place. Preserve team decisions unless the task changes them. Keep progress notes, debugging logs and one-off workarounds out of this file.
- Review the final diff for contradictions and mention any changes to this guide in your handoff. If you cannot edit it, report what needs updating.

## Working in this repository

- The Git root is the ROS 2 Jazzy workspace. Run colcon here. Packages live directly under `src/`.
- Read the relevant manifests, launch files, source and tests first. This guide describes the intended architecture. At initial setup the packages were scaffolds, the launch files were empty and custom interfaces had yet to be defined. Check what exists before assuming a command or endpoint works.
- Keep changes scoped to the task. Preserve existing naming, public interfaces and unrelated edits. When changing an interface, update its producers, consumers, tests, launch configuration and affected Foxglove layouts together.
- Use descriptive names and explicit units. Keep cube math, perception and trajectory calculations testable without ROS, cameras or motors. Declare direct dependencies in each package’s `package.xml`.
- Edit source under `src/`. Keep generated `build/`, `install/`, `log/`, editor databases, local credentials and machine-specific paths out of Git. Keep Python packages’ empty `resource/<package_name>` markers tracked.

## Build and test

Use Bash on Ubuntu 24.04 with ROS 2 Jazzy. From a fresh shell at the workspace root, run the relevant steps below. Dependency installation is only needed when the environment lacks packages.

```bash
source /opt/ros/jazzy/setup.bash
colcon list
sudo apt install liblgpio-dev
rosdep install --from-paths src --ignore-src --skip-keys liblgpio-dev -r -y
colcon build --symlink-install
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --verbose
```

For a focused change, use `colcon build --symlink-install --packages-up-to solve18_visualization` and `colcon test --packages-select solve18_visualization`, substituting the affected package. Rebuild and test consumers after changing shared code or interfaces. Re-source the overlay in each new terminal. Report what ran, any failures, and what still requires hardware. Generated lint tests alone do not establish that the robot works.

## Package boundaries

| Package | Build type | Responsibility |
| --- | --- | --- |
| `solve18_orchestrator` | ament_python | The orchestrator stores the latest compressed images, requests a solution on rescan and forwards explicit confirmation. It rejects competing button requests while awaiting a reply. Cancellation handling is planned. |
| `solve18_solver` | ament_python | Hosts the ScanAndSolveCube service stub. Image decoding, cube reconstruction, validation, solving and replay verification are planned. |
| `solve18_visualization` | ament_python | The visualizer renders scans and animates preview turns. Its `moves.py` module handles cube orientation, move parsing and sticker permutations without ROS. Live motion tracking is planned. No physical control. |
| `solve18_controller` | ament_cmake | Solve18Controller claims six position interfaces. It validates and remaps moves, then commands timed push, turn and retract phases. Physical motor I/O, feedback and pause are pending. |
| `solve18_interfaces` | ament_cmake | Shared ROS service definitions for ExecuteSolution and ScanAndSolveCube. |
| `solve18_hardware` | ament_cmake | Builds the `solve18_hardware/Solve18Hardware` ros2_control plugin. GPIO output claims through lgpio and shared driver enable follow the hardware lifecycle. Step generation, feedback and driver fault detection are pending. |
| `solve18_description` | ament_cmake | Geometry-free Xacro with six position command interfaces and a selectable ros2_control hardware plugin. |
| `solve18_bringup` | ament_cmake | Launch composition, deployment parameters and exported Foxglove layouts. |

Use the existing singular `solve18_controller` package. Its `src/solve18_controller.cpp` handles configuration, lifecycle and the timed update loop, `services.cpp` manages requests and queuing, and `joint_mapping.cpp` handles joint selection and pusher depth lookup. Keep move notation and orientation math in the ROS-independent `src/moves.hpp`. Define custom ROS types in `solve18_interfaces` with `ament_cmake` and rosidl. Keep message definitions independent of application code. If motion code is C++, share notation specifications and test vectors with the Python library.

## Deployment

- After building and sourcing the overlay, for development run `ros2 launch solve18_bringup rpi.launch.py use_mock_hardware:=true` to publish `/robot_description` with the installed `config/hardware.yaml`. `robot_state_publisher` publishes the model and `ros2_control_node` starts the controller manager at 100 Hz with `mock_components/GenericSystem` for this command. The hardware component creates the `/solve18_hardware` node. The spawner loads and activates `solve18_controller/Solve18Controller` as `solve18_controller`. The controller writes position commands during execution. The Pi launch default `use_mock_hardware:=false` selects `solve18_hardware/Solve18Hardware` and enables physical driver control at hardware activation, which may precede controller activation. This launch also starts the orchestrator. Run `ros2 run solve18_orchestrator solve18_orchestrator` separately only when the launch is stopped.
- The Pi launch starts two `v4l2_camera` nodes under `camera_1` and `camera_2`. The defaults `camera_1_device:=/dev/video0` and `camera_2_device:=/dev/video2` are unverified. Check capture devices with `v4l2-ctl --list-devices` and override both launch arguments with stable device paths for deployment.
- Run `ros2 launch solve18_bringup laptop.launch.py` on the workstation to start Foxglove Bridge, `solve18_solver` and `solve18_visualizer`. Open Foxglove separately and connect to `ws://127.0.0.1:8765`. Import `foxglove/Solve18.json` or select the `cube` frame and `/solve18_visualizer/marker_array` in a 3D panel. For standalone preview, run `ros2 run solve18_visualization visualizer` before rescanning so it receives both volatile topics.
- For standalone testing, run `ros2 run solve18_solver solve18_solver` only when the laptop launch is stopped. Keep the solver movable to the Pi or a Proxmox VM and the visualizer independently relocatable. Use ROS names, launch arguments and remappings. Keep hostnames, network addresses and USB device paths out of application logic. Run one active solver per service name.
- For distributed testing, check matching interfaces, ROS domain, discovery and reachable peer addresses. Campus networking may limit multicast. Test actual service calls before relying on remote deployment.
- Use simulated hardware and recorded image pairs for development. Keep physical motion local and independent of dashboard refreshes or network timing.

## Intended ROS contract

Use relative names in nodes and set namespaces in launch files. The table gives target resolved names. Prefer existing ROS types for simple commands. Keep related state in one message when consumers need a consistent snapshot.

| Interface | Kind | Behavior |
| --- | --- | --- |
| `/camera_{1,2}/image_raw/compressed` | CompressedImage topics | The orchestrator subscribes with sensor data QoS and preserves original timestamps. The latest frames are independent. Pairing and freshness checks are planned. |
| `/camera/{front,rear}/snapshot/compressed` | CompressedImage topics | Frozen pair used for the current scan. Preserve the original timestamps. |
| `/robot/cancel` | std_srvs/srv/Trigger service | Planned orchestrator cancellation service. |
| `/solve18_orchestrator/rescan` | std_srvs/srv/Trigger | Invalidate the old plan, send the latest images and wait for the solver. Both buttons reject requests while waiting for either downstream service. Use the single-threaded executor with reentrant button callbacks. |
| `/solve18_orchestrator/confirm_and_execute` | std_srvs/srv/Trigger | Forward the stored solution once confirmed and return the controller’s acceptance response. Acceptance consumes the plan. |
| `/robot/{pause,resume,reset}` | Services | Planned operator commands. |
| `/solve18_solver/scan_and_solve` | solve18_interfaces/srv/ScanAndSolveCube | The orchestrator client sends `camera_1_image` and `camera_2_image` as sensor_msgs/CompressedImage and expects a 150-character `cube_state` and whitespace-separated `solution` string. The stub ignores both images and returns a fixed example scramble and its five-move solution for simulation. The orchestrator checks the state length before publishing or saving a plan. |
| `/solver/detect` | DetectCube service | Same perception path without solving, for preflight and final verification. |
| `/solve18_controller/execute` | solve18_interfaces/srv/ExecuteSolution | Takes the whitespace-separated `solution` from ScanAndSolveCube. The controller accepts 36 tokens across URFDLB, using outer and unnumbered two-layer wide turns with optional prime or half-turn suffixes. Numbered wide turns are preview-only. It rejects the entire request on the first invalid token and names it in the response. Empty solutions are valid. Activation commands zero extension for all three pushers before creating the execute and cancel services. Deactivation removes both services. Execution requires an idle controller. The update loop commands each queued move through PUSHING, TURNING and RETRACTING, reaching FINISHED after commanding zero extension. Deactivation discards the plan. |
| `/solve18_controller/cancel` | std_srvs/srv/Trigger | Returns false when idle. Cancellation discards pending moves and lets the current move finish through retraction. Success acknowledges the request and does not confirm a physical stop. |
| `/robot/state`, `/robot/progress` | Topics | Physical state, errors and progress for operators. |
| `/solve18_orchestrator/cube_state`, `/solve18_orchestrator/solution` | std_msgs/msg/String topics | Each successful rescan publishes the solver’s cube state and solution once, including an empty solution for a solved cube. Live state and move progress are planned. |
| `/solve18_visualizer/{rewind,play_pause,fast_forward}` | std_srvs/srv/Trigger services | Play/pause animates each move over 0.5 seconds and can pause mid-turn. Play after completion restarts from the scan. Rewind and fast forward pause and step to the previous or next move boundary. |
| `/solve18_visualizer/marker_array` | visualization_msgs/msg/MarkerArray topic | Scans and preview frames show a body and 150 stickers with a move label during and after playback in the `cube` frame with transient-local depth 1. Bad counts or centers leave the last valid display intact. |
| `/visualization/state`, `/visualization/progress` | Topics | Planned display mode and progress for the current preview or live execution. |

For orchestrator controls use Foxglove Service Call panels for `/solve18_orchestrator/rescan` and `/solve18_orchestrator/confirm_and_execute` with `{}`. Direct controller calls bypass the orchestrator busy check. No completion event is published. Before enabling physical motion, enforce scan verification and confirmation for all callers and report completion and position certainty.

Use sensor-compatible QoS and shallow queues for cameras. For latest state, solution and snapshots, consider reliable transient-local depth 1 with compatible subscribers. Explicitly invalidate stale retained plans. Never replay motion commands on reconnect.

## Scan and execution rules

1. On scan, assign a new scan ID and invalidate the previous plan. Wait for two fresh frames captured while the cube is stationary. Check age, timestamp skew and timeouts. Test that front and rear USB identities survive reboot.
2. Call the solver asynchronously with the original compressed messages. Decode with cv_bridge into OpenCV BGR images in the solver. Avoid streaming raw video to the remote solver. Discard late responses from cancelled or superseded scans.
3. Validate the detected state and replay the proposed moves in software. Reject unsupported moves before any motor moves. Enter READY for review. A solved cube with an empty solution is valid.
4. Only explicit confirmation of a valid current plan can start execution. Check that the cube still matches the scan. Reject duplicate execution requests and stale confirmations. If several operators can confirm, bind confirmation to the displayed scan ID.
5. Stop preview on confirmation and follow physical execution from move zero. Update estimated facelets once per completed move. Pause at a mechanically safe boundary. Call the cancel service and confirm the physical stop before continuing. Require a new scan if position is uncertain.
6. Capture fresh images after settling and verify the observed state before reporting SOLVED. A completed pulse train cannot prove that the motor or cube moved correctly.

## Cube conventions

- Use exactly 150 facelets in URFDLB order, 25 per face, row-major as viewed from outside. Letters refer to fixed center identities. Preserve the observed center-to-color mapping for rendering.
- Use the following adjacent faces for each face’s top and right edges. Check camera transforms and external solver adapters against this convention.

| Face | Top | Right |
| --- | --- | --- |
| U | B | R |
| R | U | B |
| F | U | R |
| D | F | R |
| L | U | F |
| B | U | L |

- Use ordered move tokens such as `R`, `U'`, `F2` and `Rw`. Clockwise is viewed from outside the moving face. Normalize solver-specific notation at the boundary. Validate 25 of each letter, fixed centers and piece legality where supported.
- Test move/inverse pairs, four quarter turns, half turns, wide turns, orientation fixtures, serialization round trips and known scrambles. Include asymmetric cases that catch a mirrored rear view.
- **Layer selection** — Each pusher controls how far the cube enters its paired rotator. The rotator turns 1, 2, 3 or 4 adjacent layers together, counting from the face nearest the rotator. For R, U and F, select one layer for outer turns and two for wide turns. For L, D and B, select the complementary four or three layers, respectively. Prime and half-turn suffixes leave the target depth unchanged. Each solution starts in the scanned URFDLB frame. The controller remaps later moves to account for whole-cube orientation changes from complementary turns. A new solution requires a fresh scan aligned to the physical sides.

## Hardware and visualization

- Link names identify physical sides of the mechanism. Before a turn, each pusher feeds its opposite rotator. The pairs are `pusher_D` → `rotator_U`, `pusher_L` → `rotator_R` and `pusher_B` → `rotator_F`. The controller claims rotators in R, U, F order followed by pushers in L, D, B order. Append `_joint` for joint names and GPIO keys, and `/position` to the joint name for controller interfaces. The model omits physical axis directions and frame offsets.
- Standalone Xacro defaults to mock hardware. The Pi launch overrides it with the physical plugin by default. The physical Solve18 plugin configures GPIO during lifecycle transitions. Its read and write callbacks currently perform no I/O. Neither configuration declares joint state interfaces. Pusher zero is retracted. The 50 mm stroke, effort and velocity limits are simulation placeholders. Calibrate each pusher’s four engagement depths before using them for physical turns.
- `src/solve18_bringup/config/ros2_controllers.yaml` provides the `solve18_controller` controller with four shared example extensions in meters under `pusher_positions_m` (`one_layer` through `four_layers`). The provisional durations `push_duration_s`, `retract_duration_s` and `rotator_duration_s` are each set to 0.5 seconds. The Pi launch passes the file to the controller manager, which forwards it to the controller. All seven parameters require explicit double values (unquoted decimals). Missing values prevent configuration. Configuration requires finite positive durations and finite positive depths increasing with layer count. The controller interpolates linearly using elapsed control periods. Rotation duration applies to both quarter and half turns. Rotator commands accumulate in radians, with positive clockwise as viewed from the rotator side. The Xacro sets all six initial position commands to zero (radians for rotators, meters for pushers). This does not home the motors. Pusher zero and rotation signs are assumptions without measured feedback. Verify travel and calibration for each pusher before enabling motion.
- Configure one shared `enable_pin` and per-joint `step_pin`, `dir_pin` and `invert_direction` in `src/solve18_bringup/config/hardware.yaml`. The hardware plugin loads all 13 pin numbers directly during initialization and assumes valid integer values. Each joint requires an unquoted `invert_direction` boolean. Xacro emits `True` or `False` in the URDF. Set it to `true` to reverse the DIR signal for that motor without changing controller coordinates. Use BCM GPIO numbers on the verified header chip. Physical configuration rejects negative pins (including unassigned `-1`) and duplicates.
- Building `solve18_hardware` requires `liblgpio-dev`. Install it with apt on the workstation and Pi. The Jazzy rosdep database lacks this key, so the command above skips it after installation.
- Explicitly pass `use_mock_hardware:=true` for development. The Solve18 plugin uses `lgGpiochipOpen(0)` for physical operation. Verify with `gpiodetect` and `gpioinfo` that gpiochip0 controls the header on the target Pi. Check line ownership, wiring and safe enable state before running the Pi launch with its physical default. This can energize all six motors immediately on launch. Configuration claims active-low TMC2209 ENN high first, then STEP low and DIR according to inversion. Hardware activation drives ENN low. Deactivation drives it high. Cleanup, error and shutdown attempt to disable before closing the chip. Verify an external pull-up keeps ENN disabled before startup and after release. The polarity and wiring are untested. Controller deactivation alone does not disable the hardware.
- From the workspace root with ROS sourced, expand the model with `xacro src/solve18_description/urdf/solve18.urdf.xacro hardware_config:="$PWD/src/solve18_bringup/config/hardware.yaml"`. The `hardware_config` argument is required even for mock hardware.
- Six TMC2209 STEP/DIR drivers are planned. Step pulse generation, pusher steps per meter, homing and travel limits remain to be implemented or verified. Keep pulse timing below the ROS orchestration layer.
- The hardware plugin loads `motor_steps_per_rev` (200 full steps per revolution) and `microsteps` (8 pulses per full step) for all six motors from `hardware.yaml`. The three pushers share `pusher_travel_per_rev_m` (0.08011061266 meters per motor revolution). The plugin calculates `pulses_per_unit` in pulses per radian for rotators and pulses per meter for pushers. Each motor’s `scheduled_steps` starts at zero and remains unused until pulse generation is implemented. These are provisional settings. Measure each pusher before using a shared travel value. Loading the settings does not program the drivers or generate pulses.
- Treat 200 full steps/rev, 1/8 microstepping, direct drive and a 250 ms quarter turn as provisional. Those assumptions imply 400 pulses per quarter turn and 1.6 kHz average. Verify motor ratings, gearing, microstep settings, GPIO mapping, direction, acceleration and timing under load before use.
- Default development runs to simulated outputs. Keep drivers disabled through initialization. Avoid live actuation during routine builds or tests. Never auto-resume after faults or restart. Software cancel and the independent hardware emergency stop serve different purposes.
- Keep the initial scan, preview state and estimated physical state separate. Preview must never advance physical progress. Reconcile live animation at move boundaries. Use stable marker namespaces and IDs. The visualizer can disconnect without driving or interrupting the motors.
- Publish the scan before its solution. A new scan resets playback and clears the previous moves. Preview supports outer turns and wide turns such as `Rw`, `2Rw`, `3Rw` and `4Rw`, with prime or half-turn suffixes. Unsupported tokens disable playback for that solution.
- The scan display uses +X right, +Y back, +Z up and one display meter per sticker pitch. URFDLB maps to white, red, green, yellow, orange and blue until the scan includes a color mapping.
- Store new exported Foxglove JSON layouts under `src/solve18_bringup/foxglove/`. Keep preview buttons distinct from physical controls. Test rescan during preview, confirm during preview, late solver replies, camera loss, cancellation, failed verification and dashboard reconnection with simulated hardware.
