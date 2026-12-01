%% 1D Consensus Comparison for a 6-Drone Swarm (Altitude Synchronization)
% Case Study: Six autonomous quadcopters synchronize their flying altitude
% without a central controller using the decentralized consensus law:
%   xdot = -L * x
%
% This script compares three fundamental communication topologies:
%   1. Disconnected Graph       -> Fails global consensus (splits into 2 clusters)
%   2. Connected Undirected     -> Converges to the initial average altitude (3.5 m)
%   3. Directed Leader-Follower -> All drones track the Leader's altitude (Drone 5 = 5.0 m)

clear; clc; close all;

% Automatically add functions/ folder to the MATLAB path
scriptDir = fileparts(mfilename('fullpath'));
rootDir   = fileparts(scriptDir);
addpath(fullfile(rootDir, 'functions'));

% Initial altitudes of the 6 drones (meters)
x0 = [1; 2; 3; 4; 5; 6];

%% 1. Disconnected Graph (Undirected, Two Separate Sub-swarms)
% Drones 1-4 are connected and Drones 5-6 are connected, with no bridge link
D1 = diag([1 3 2 2 1 1]);
A1 = [
    0 1 0 0 0 0;
    1 0 1 1 0 0;
    0 1 0 1 0 0;
    0 1 1 0 0 0;
    0 0 0 0 0 1;
    0 0 0 0 1 0
];
L1 = D1 - A1;
[t1, x1] = ode45(@(t, x) consensus_dynamics(t, x, L1), [0 12], x0);

%% 2. Connected Undirected Graph (Fully Connected Network)
% A bidirectional bridge between Drone 4 and Drone 5 unifies the entire swarm
D2 = diag([1 3 2 3 2 1]);
A2 = [
    0 1 0 0 0 0;
    1 0 1 1 0 0;
    0 1 0 1 0 0;
    0 1 1 0 1 0;
    0 0 0 1 0 1;
    0 0 0 0 1 0
];
L2 = D2 - A2;
[t2, x2] = ode45(@(t, x) consensus_dynamics(t, x, L2), [0 16], x0);

%% 3. Directed Leader-Follower (Spanning Tree Rooted at Drone 5)
% Row 5 is all zeros -> Drone 5 acts as the Leader (fixed altitude 5.0 m)
D3 = diag([1 1 1 2 0 1]);
A3 = [
    0 1 0 0 0 0;
    0 0 0 1 0 0;
    0 1 0 0 0 0;
    0 0 1 0 1 0;
    0 0 0 0 0 0;
    0 0 0 0 1 0
];
L3 = D3 - A3;
[t3, x3] = ode45(@(t, x) consensus_dynamics(t, x, L3), [0 30], x0);

%% 1x3 Subplot Visualization
colors = [
    0.00 0.45 0.74;  % Drone 1 - Blue
    0.85 0.33 0.10;  % Drone 2 - Orange
    0.93 0.69 0.13;  % Drone 3 - Gold
    0.49 0.18 0.56;  % Drone 4 - Purple
    0.80 0.10 0.10;  % Drone 5 - Red (Leader in Case 3)
    0.20 0.65 0.32   % Drone 6 - Green
];

fig = figure('Color', 'w', 'Position', [80, 120, 1420, 460], ...
             'Name', '1D Consensus Comparison - Drone Swarm');
if exist('theme', 'file')
    theme(fig, 'light');
end

% --- Subplot 1: Disconnected Graph ---
subplot(1, 3, 1); hold on; grid on; box on;
for i = 1:6
    plot(t1, x1(:, i), 'LineWidth', 2.0, 'Color', colors(i, :));
end
yline(2.5, '--k', 'Cluster 1 (2.5 m)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
yline(5.5, '--k', 'Cluster 2 (5.5 m)', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(a) Disconnected Graph', 'Splits into 2 Clusters'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'FontSize', 10);
ylabel('Drone Altitude, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 12]);

% --- Subplot 2: Connected Undirected Graph ---
subplot(1, 3, 2); hold on; grid on; box on;
for i = 1:6
    plot(t2, x2(:, i), 'LineWidth', 2.0, 'Color', colors(i, :));
end
yline(mean(x0), '--k', 'Average = 3.5 m', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(b) Connected Undirected Graph', 'Converges to Initial Average'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'FontSize', 10);
ylabel('Drone Altitude, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 16]);

% --- Subplot 3: Directed Leader-Follower ---
subplot(1, 3, 3); hold on; grid on; box on;
hLines = gobjects(6, 1);
for i = 1:6
    lw = 2.0;
    if i == 5
        lw = 2.8; % Highlight Leader trajectory
    end
    hLines(i) = plot(t3, x3(:, i), 'LineWidth', lw, 'Color', colors(i, :));
end
yline(x0(5), '--k', 'Leader Target = 5.0 m', 'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
title({'(c) Directed Leader-Follower', 'Spanning Tree Rooted at Drone 5'}, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'FontSize', 10);
ylabel('Drone Altitude, z (m)', 'FontSize', 10);
ylim([0.5 6.5]); xlim([0 30]);

legend(hLines, {'Drone 1', 'Drone 2', 'Drone 3', 'Drone 4', 'Drone 5 (Leader)', 'Drone 6'}, ...
       'Location', 'southeast', 'FontSize', 8.5);

sgtitle('Altitude Synchronization (1D Consensus) in a 6-Drone Swarm', ...
        'FontSize', 13, 'FontWeight', 'bold');

%% Export Figure to assets/
assetsDir = fullfile(rootDir, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
outPath = fullfile(assetsDir, 'consensus_1d_comparison.png');
exportgraphics(fig, outPath, 'Resolution', 200);
fprintf('Simulation complete. Figure saved to: %s\n', outPath);
