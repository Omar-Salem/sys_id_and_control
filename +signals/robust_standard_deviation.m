function sigma = robust_standard_deviation(samples, dimension)
% Gaussian-consistent standard deviation estimate from median absolute deviation.
gaussianMadScale = 1.4826;
sigma = gaussianMadScale * mad(samples, 1, dimension);
end
