# System Identification and Control

Firmware and MATLAB workflows for identifying and controlling physical plants.

## Get started

Follow these steps once, then use the guide for the plant you want to run.

1. **Clone the repository.** Replace `<repository-url>` with the Git URL:

   ```sh
   git clone <repository-url>
   cd sys_id_and_control
   ```


2. **Install MATLAB Desktop.** MathWorks offers a [30-day trial](https://au.mathworks.com/campaigns/products/trials.html)


3.   **macOS on Apple Silicon shortcut:** run `./install_requirements.sh` to install the requirements listed in steps 3 & 4. It targets `R2026b` by default; to choose another release, for example `R2025b`, run `./install_requirements.sh R2025b`.

4. These products are needed by the repo:
   - Control System Toolbox
   - MATLAB Coder
   - Optimization Toolbox
   - Robust Control Toolbox
   - Signal Processing Toolbox
   - Simulink
   - Simulink Coder
   - Statistics and Machine Learning Toolbox
   - System Identification Toolbox

5. **Install PlatformIO.** If you did not use the macOS shortcut above, install [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html) or PlatformIO IDE for your operating system.

4. **Configure the firmware connection.**
   - **Wi-Fi credentials:** for Wi-Fi enabled firmware, copy `firmware/wifi_credentials.example.txt` to `firmware/wifi_credentials.txt` and enter your network name and password. The local credentials file is ignored by Git.
   - **Network access:** connect the computer and plant MCU to the same network. If prompted, allow MATLAB and the upload tool to access local network devices.
   - **USB serial ports:** set `upload_port` and `monitor_port` in the relevant firmware project's `platformio.ini` to match your device.

5. **Initialize MATLAB for this repository.** Open MATLAB Desktop, set the current folder to the repository root, and run:

   ```matlab
   setup_sys_id_paths
   ```

6. **Choose a plant workflow.** Follow its guide from the repository root:

   - **DC motor closed loop:** the [DC motor guide](sys_id/plants/dc_motor/README.md) covers identification, controller generation, firmware upload, and the velocity reference UI.
   - **DC motor estimator comparison:** run `run("sys_id/plants/dc_motor_velocity_diagnostics/open_loop/scripts/run_dc_motor_velocity_estimator_comparison.m")` in MATLAB. The script prompts you to flash the separate diagnostic plant, which captures T, M, and Hybrid estimates simultaneously.
   - **Thrust stand:** the [thrust stand guide](sys_id/plants/thrust_stand/README.md) covers MATLAB prompted thrust readings and static map fitting.
   - **Quadrature encoder:** the [quadrature encoder guide](sys_id/plants/quadrature_encoder/README.md) covers upload and MATLAB monitoring.
   - **Other plants:** firmware and configurations are under `firmware/plants/`; add hardware setup and run instructions alongside each MATLAB workflow.
