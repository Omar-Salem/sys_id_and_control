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
A generated filter returns `Status="RequiresFirmwareValidation"` with `Passed=false`;
identification stays blocked until deployment and fresh successful validation.

## Recorded hardware regression tests

Run `setup_sys_id_paths`, then `runtests('tests','IncludeSubfolders',true)`.
Tests load the tracked DC motor velocity experiments from
`sys_id/plants/dc_motor_velocity/data/dc_motor_velocity_validation.mat` and
`sys_id/plants/dc_motor_velocity/data/dc_motor_velocity_open_loop.mat`. They replay unchanged measured
samples through validation, model evaluation, selection and controller readiness.
These replays do not acquire new hardware data or validate a different plant.
The velocity and position entry scripts save their real experiment results automatically.
No fabricated responses, sensor records or synthetic fixtures are used. Tests for
other plants require their own recorded experiments before they can be restored.
