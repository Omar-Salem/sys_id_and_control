# System Identification and Control

Firmware and MATLAB workflows for identifying and controlling physical plants.

## Get started

Follow these steps once, then use the guide for the plant you want to run.

1. **Clone the repository:**

   ```sh
   git clone git@github.com:Omar-Salem/sys_id_and_control.git
   cd sys_id_and_control
   ```

2. **Install MATLAB Desktop and the products for your workflow.** MathWorks provides a [MATLAB trial](https://au.mathworks.com/campaigns/products/trials.html). Consult the plant guide for its requirements. The main identification and controller-generation workflows use:

   - Control System Toolbox
   - MATLAB Coder
   - Optimization Toolbox
   - Robust Control Toolbox
   - Signal Processing Toolbox
   - Simulink
   - Simulink Coder
   - Statistics and Machine Learning Toolbox
   - System Identification Toolbox

   Additional products included in the installer bundle are:

   - Parallel Computing Toolbox, for parallel nonlinear candidate fitting. Without it, fitting runs serially.
   - Model Predictive Control Toolbox, for the aeropendulum nonlinear MPC candidate.
   - Simscape Multibody.

   **macOS on Apple Silicon shortcut:** with Homebrew installed, run `./install_requirements.sh` to install MATLAB, the complete product bundle above, and PlatformIO. It targets `R2026b` by default. To select another release, pass it as an argument, for example `./install_requirements.sh R2025b`.

3. **Install PlatformIO.** If you did not use the macOS shortcut, install [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html) or PlatformIO IDE for your operating system.

4. **Configure the firmware connection.**

   - **Wi-Fi credentials:** for Wi-Fi enabled firmware, copy `firmware/wifi_credentials.example.txt` to `firmware/wifi_credentials.txt` and enter your network name and password. The local credentials file is ignored by Git.
   - **Network access:** connect the computer and plant MCU to the same network. If prompted, allow MATLAB and the upload tool to access local network devices.
   - **USB serial ports:** set `upload_port` and `monitor_port` in the relevant firmware project's `platformio.ini` to match your device.

5. **Initialize MATLAB for this repository.** Open MATLAB Desktop, set the current folder to the repository root, and run:

   ```matlab
   setup_sys_id_paths
   ```

6. **Choose a plant workflow.** Follow its guide from the repository root:

   - **DC motor velocity:** the [DC motor velocity guide](sys_id/plants/dc_motor_velocity/README.md) covers validation, identification, controller generation, firmware upload, and the velocity reference UI.
   - **DC motor position:** the [position guide](sys_id/plants/dc_motor_position/README.md) covers validation, unwrapped startup-relative angle, pulse identification, position firmware and the angle reference client.
   - **Aeropendulum:** the [aeropendulum guide](sys_id/plants/aeropendulum/README.md) covers validation, nonlinear identification, and control workflows.
   - **Self-balancing motors:** the [self-balancing guide](sys_id/plants/self_balancing/README.md) covers simultaneous motor validation. Use [run_self_balancing_validation_sequence.m](sys_id/plants/self_balancing/open_loop/scripts/run_self_balancing_validation_sequence.m) to complete one motor's validation before starting the other, with the inactive motor held at zero.
   - **Thrust stand:** the [thrust stand guide](sys_id/plants/thrust_stand/README.md) covers MATLAB prompted thrust readings and static map fitting.
   - **Quadrature encoder:** the [quadrature encoder guide](sys_id/plants/quadrature_encoder/README.md) covers upload and MATLAB monitoring.

Firmware and shared hardware configurations are under `firmware/plants/`; MATLAB workflows and plant guides are under `sys_id/plants/`.

## Acquisition firmware verification

Build and upload the matching open-loop PlatformIO project before validation or identification. The shared version-4 startup handshake verifies the plant/channel contract, sampling period, and a SHA-256 fingerprint of the current firmware build inputs before MATLAB sends a run request or command samples. Shared libraries, reused plant sources, configuration, build scripts and generated filter headers are covered. A local build manifest is required; missing builds, older protocols and stale fingerprints stop acquisition with a build/upload instruction. Wi-Fi credential contents are hashed but are not written into the manifest.

Each acquired run retains its verified `FirmwareIdentity`. Validation and identification retain the same identity and reject changes between captures. Identification also rejects saved validation without a verified identity or with an identity that no longer matches local firmware inputs. Existing recordings remain available for analysis, but they cannot establish validation for this contract: upload matching firmware and acquire fresh validation. Compiling does not upload firmware.

## Plant policies in the identification workflow

The shared stages acquire and prepare filtered measurements, evaluate models, and
check the implemented controller. Plant code supplies the probe plan and analysis,
identification experiment design, estimator assumptions, model admissibility, and
controller tuning target. `SystemDynamicsPlanner` takes a planning function;
`SystemDynamicsAnalysis` takes an analysis function that consumes the acquired
dataset. `step_plan` and the step-response fitters are explicit choices made by
the existing plants, rather than requirements of shared probe analysis.

`IdentificationPolicy.plan` returns the experiment profile. Its `Design` carries
`FrequencyReferenceHz`, `TransitionTimeSeconds`, `DurationSeconds`, and
`MaximumDelaySeconds`: planning decisions, not claims that every plant has a
finite DC gain, bandwidth, or settling time. The current motor and aeropendulum
policies derive these decisions from their existing measured dynamics.

Linear identification injects its plant policy into `LinearModelFitter`, including
the three family estimators and model-structure assessment. Selection and controller
robustness use that assessment; closed-loop stability and robustness requirements
remain mandatory. `dc_motor_position` supplies reversing pulse experiments and
estimators that retain one position integrator. Changing the configured output
from speed to angle alone is insufficient. Position hardware captures are still
required to validate that plant.

Velocity, position and aeropendulum identification all enter `run_identification`.
It owns the validation prerequisite, fixed characterization/acquisition/richness/
fitting/control sequence, primary evidence file, capture retention and failure
status. `LinearIdentificationWorkflow` supplies the existing linear fitting and
verified PID implementation using motor policies. `AeropendulumIdentificationWorkflow`
supplies the existing protected characterization and nonlinear fitting, including
its measured thrust calibration and per-round candidate checkpoints.

Artifacts distinguish `IdentificationPassed`, `ControlStatus`, and
`ControllerIsDeploymentReady`. Aeropendulum currently ends with
`Status="IdentificationComplete"`, `ControlStatus="NotImplemented"`, and
`Passed=false`; it has no implemented control pipeline and is not deployment ready.
A successful motor workflow ends with `Status="DeploymentReady"` and `Passed=true`.

Current dynamic validation entry points use `run_plant_validation`. The shared
runner owns characterization, sampling audit, noise/filter qualification,
repeatability and output-coverage phases, capture retention, partial results and
failure handling. `ChannelValidationWorkflow` preserves simultaneous per-channel
motor and electrical validation with the existing policies.
`AeropendulumValidationWorkflow` preserves protected ringdowns and dynamics before
its sanity staircase, adaptive and dynamic noise qualification, filter design and
independent repeatability. Its output coverage reuses the qualified sanity map.
Plants with an identification workflow reuse its chirp, duration and operating
bounds for repeatability and apply the configured model-fit baseline to
leave-one-run-out response predictions. Plant policies retain physical preparation,
balanced commands and measurement coordinates. Calibration-only motor and ESC
checks retain their explicit two-tone response-span qualification.
A generated filter returns `Status="RequiresFirmwareValidation"` with `Passed=false`;
identification stays blocked until deployment and fresh successful validation.

## Recorded hardware regression tests

The DC motor velocity baseline uses the `t_method` firmware environment, which is
also its default build. Changing estimator variants requires explicit validation scope.

The required gate runs repository rules and all MATLAB tests tagged `DCMotor`, covering DC motor velocity and position:

```sh
tests/run_tests.sh /Applications/MATLAB_R2026b.app/bin/matlab
```

Pass the installed MATLAB executable explicitly on other systems. Configure the
same automatic pre-commit gate once per checkout:

```sh
git config core.hooksPath .githooks
git config test.matlab /absolute/path/to/matlab
```

The MATLAB suite requires Parallel Computing Toolbox and uses two local process
workers to limit contention during model fitting and code generation. Every motor test
contributes to the same complete gate result. Other plants and standalone encoder
edge-capture tests remain available through MATLAB test discovery, but are outside
the active gate for now; the runner lists them explicitly. Code-generation runs use isolated
temporary folders.

The gate exits unsuccessfully for failed or incomplete tests, missing recordings,
fixture hash mismatches, or source files and canonical captures changing during the run. Both motor
plants require fixed-length TCP replay from their latest validation and open-loop
captures, in addition to workflow and interactive TCP replay. Older captures without
the actual wire exchange fail explicitly and must be reacquired on hardware.
Changes to firmware or the host transport sources require new hardware wire captures;
replay of an older successful stream does not establish live transport correctness.
Running a selected test is diagnostic only; it does
not satisfy the gate. `AGENTS.md` requires this gate before completing changes.

Motor workflow tests read the latest canonical validation and open-loop captures
through `tests/hardware_fixture.m`. Auxiliary wire and fault captures use the
SHA-256 manifest in `tests/fixtures/hardware/manifest.json`. Missing required motor
recordings remain explicit gate failures; older passing runs cannot substitute.

The interactive regression runs `run_plant_validation` and
`ChannelValidationWorkflow.coverage`, including `Firmware.read_interactive_session`.
Its replay connection supplies unchanged recorded TCP read/write bytes and receive
times. The production loop performs the handshake, command echo checks, refills,
partial callbacks, hold transitions and close-on-stop. It opens no hardware socket.
Live interactive acquisition saves its actual wire trace beside the firmware log,
including when an exception prevents the run from returning. Capturing a new
fixture operates the real plant; running the regression suite does not.
