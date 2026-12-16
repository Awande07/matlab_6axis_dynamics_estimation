function meas = simulateNoisyEncoders(sim, sigma, varargin)
%SIMULATENOISYENCODERS Add Gaussian noise to the true joint positions.
%
%   meas = SIMULATENOISYENCODERS(sim, sigma) takes a simulation struct
%   (from simulateForwardDynamics) and returns a struct with the same
%   time vector, plus noisy joint-position measurements:
%       meas.t   - time vector (Nx1)
%       meas.z   - noisy measurements (Nx6)
%       meas.q   - true joint positions (Nx6, for reference/plotting)
%       meas.qd  - true joint velocities (Nx6, for reference/plotting)
%       meas.sigma - noise std (rad)
%
%   The noise model is:
%       z(k) = q(k) + sigma * randn(6,1)
%   with i.i.d. Gaussian noise, zero mean, std sigma, on each joint.
%
%   Optional name-value:
%       'Seed' - set the RNG seed for reproducibility (default: no seed)
%
%   Example:
%       sim  = simulateForwardDynamics(...);
%       meas = simulateNoisyEncoders(sim, 0.02);   % 0.02 rad std noise
%
%   Author: Awande Lindani Gcabashé
%   Date:   December 2026

% ---- Parse inputs ----
p = inputParser;
addParameter(p, 'Seed', []);
parse(p, varargin{:});
opts = p.Results;

if ~isempty(opts.Seed)
    rng(opts.Seed);
end

N = numel(sim.t);

% ---- Generate noisy measurements ----
noise = sigma * randn(N, 6);
z = sim.q + noise;

% ---- Pack ----
meas.t     = sim.t;
meas.z     = z;
meas.q     = sim.q;
meas.qd    = sim.qd;
meas.sigma = sigma;
end