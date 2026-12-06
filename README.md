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
    - **Quadrature encoder:** the [quadrature encoder guide](sys_id/plants/quadrature_encoder/README.md) covers upload and MATLAB monitoring.

Firmware and shared hardware configurations are under `firmware/plants/`; MATLAB workflows and plant guides are under `sys_id/plants/`.