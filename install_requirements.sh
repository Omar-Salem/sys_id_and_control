#!/usr/bin/env bash

products=(
  Control_System_Toolbox
  MATLAB_Coder
  Optimization_Toolbox
  Robust_Control_Toolbox
  Signal_Processing_Toolbox
  Simulink
  Simulink_Coder
  Statistics_and_Machine_Learning_Toolbox
  System_Identification_Toolbox
)

sudo curl -L -o /usr/local/bin/mpm https://www.mathworks.com/mpm/maca64/mpm
sudo chmod +x /usr/local/bin/mpm
sudo HOME="${HOME}" mpm install --release=R2026a --products "${products[@]}" --matlabroot=/Applications/MATLAB_R2026a.app


brew install platformio -y --quiet
