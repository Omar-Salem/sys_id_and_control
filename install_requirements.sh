#!/usr/bin/env bash

# Set release from the first argument, defaulting to R2026b if empty
RELEASE="${1:-R2026b}"

products=(
  Control_System_Toolbox
  MATLAB_Coder
  Optimization_Toolbox
  Parallel_Computing_Toolbox
  Robust_Control_Toolbox
  Signal_Processing_Toolbox
  Simulink
  Simulink_Coder
  Statistics_and_Machine_Learning_Toolbox
  System_Identification_Toolbox
  Model_Predictive_Control_Toolbox 
  Simscape_Multibody
)

# Download and configure MATLAB Package Manager (mpm)
sudo curl -L -o /usr/local/bin/mpm https://www.mathworks.com/mpm/maca64/mpm
sudo chmod +x /usr/local/bin/mpm

# Install MATLAB and products using the dynamic release variable
sudo HOME="${HOME}" mpm install --release="${RELEASE}" --products "${products[@]}" --matlabroot="/Applications/MATLAB_${RELEASE}.app"

# Install PlatformIO
brew install platformio --yes
