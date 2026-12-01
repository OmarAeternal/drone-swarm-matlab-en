function xdot = consensus_dynamics(~, x, L)
% CONSENSUS_DYNAMICS Consensus dynamics model for a Drone Swarm system.
%
%   xdot = CONSENSUS_DYNAMICS(t, x, L) computes the rate of change of the
%   states (e.g., flying altitude or 1D position) of each autonomous drone
%   under a decentralized control law with no central controller:
%
%       xdot = -L * x
%
%   Inputs:
%       ~  - Simulation time (unused explicitly; autonomous system)
%       x  - Column vector of current drone states (N x 1)
%       L  - Laplacian Matrix (N x N) representing the inter-drone
%            communication topology (L = D - A)
%
%   Output:
%       xdot - Column vector of state derivatives (N x 1)

    xdot = -L * x;
end
