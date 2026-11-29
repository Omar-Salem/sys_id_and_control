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

   - **DC motor:** the [DC motor guide](sys_id/plants/dc_motor/README.md) covers validation, identification, controller generation, firmware upload, and the velocity reference UI.
   - **DC motor estimator comparison:** run [run_dc_motor_velocity_comparison.m](sys_id/plants/dc_motor/open_loop/scripts/run_dc_motor_velocity_comparison.m) in MATLAB. It tests T, M, and Hybrid sequentially, prompting you to upload each estimator variant of the DC motor open-loop firmware and close the serial monitor before acquisition.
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
remain mandatory. A position policy must supply bounded motion experiments and
estimators that retain its declared integrators. Changing the configured output
from speed to angle alone is insufficient. No motor-position hardware policy or
position experiment capture is provided by this change. The separate commissioning
checks for steady noise, repeatability, and output range remain settling-response
checks; they are not position-plant qualification.

## Recorded hardware regression tests

Run `setup_sys_id_paths`, then `runtests('tests','IncludeSubfolders',true)`.
Tests load the tracked DC motor experiments from
`sys_id/plants/dc_motor/data/dc_motor_validation.mat` and
`sys_id/plants/dc_motor/data/dc_motor_open_loop.mat`. They replay unchanged measured
samples through validation, model evaluation, selection and controller readiness.
These replays do not acquire new hardware data or validate a different plant.
The two DC motor entry scripts save their real experiment results automatically.
No fabricated responses, sensor records or synthetic fixtures are used. Tests for
other plants require their own recorded experiments before they can be restored.
