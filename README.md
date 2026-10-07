# System Identification and Control

Firmware and MATLAB workflows for identifying and controlling physical plants.

## Shared setup

Clone the repository:

```sh
git clone <repository-url>
cd sys_id_and_control
```

The workflows use MATLAB Desktop. If you don't have MATLAB, MathWorks offers a [30-day trial](https://au.mathworks.com/campaigns/products/trials.html). Install MATLAB and these products: Control System Toolbox, MATLAB Coder, Optimization Toolbox, Robust Control Toolbox, Signal Processing Toolbox, Simulink, Simulink Coder, Statistics and Machine Learning Toolbox, and System Identification Toolbox.

Install [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html) or PlatformIO IDE for your operating system. The repository's `install_requirements.sh` is a convenience installer for macOS on Apple Silicon; it installs MATLAB R2026b by default, the products listed above, and PlatformIO. Pass a MATLAB release to select another one, for example `./install_requirements.sh R2025b`.

For Wi-Fi enabled firmware, copy `firmware/wifi_credentials.example.txt` to `firmware/wifi_credentials.txt` and fill in your network name and password. This local file is ignored by Git. Connect the computer and plant MCU to the same network. If your OS asks, allow MATLAB and the firmware upload tool to access local network devices. The upload scripts use Bash (on Windows, use Git Bash or WSL). Set the relevant firmware project's `upload_port` and `monitor_port` in `platformio.ini` to match your USB serial device.

## Plant workflows

- **DC motor closed loop:** follow the [DC motor guide](sys_id/open_loop/plants/dc_motor/README.md) to identify the motor, generate the controller, upload its firmware, and run the velocity reference UI.
- **Thrust stand:** follow the [thrust stand guide](sys_id/open_loop/plants/thrust_stand/README.md) to upload the mapper and run the static thrust map.

Other plant firmware and configurations are under `firmware/plants/`. Add each plant's hardware-specific setup and run instructions alongside its MATLAB workflow.
