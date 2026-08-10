#!/usr/bin/env bash

sudo curl -L -o /usr/local/bin/mpm https://www.mathworks.com/mpm/maca64/mpm
sudo chmod +x /usr/local/bin/mpm
sudo HOME="${HOME}" mpm install --release=R2026a --products "Statistics and Machine Learning Toolbox" --matlabroot=/Applications/MATLAB_R2026a.app
