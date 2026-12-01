function xdot = formation_dynamics(~, x, L, ref)
% FORMATION_DYNAMICS Formation Control dynamics model for a Drone Swarm.
%
%   xdot = FORMATION_DYNAMICS(t, x, L, ref) computes the velocity of each
%   autonomous drone to achieve and maintain a target formation in a
%   decentralized manner:
%
%       e    = x - ref
%       xdot = -L * e
%
%   Inputs:
%       ~   - Simulation time (unused explicitly; autonomous system)
%       x   - Column vector of current drone positions (N x 1)
%       L   - Laplacian Matrix (N x N) (or modified matrix for Leader-Follower
%             Strong Formation Control)
%       ref - Column vector of target formation coordinates (N x 1)
%
%   Output:
%       xdot - Column vector of position derivatives (N x 1)

    e = x - ref;
    xdot = -L * e;
end
