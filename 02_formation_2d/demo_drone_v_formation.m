%% Flagship Demo: 5-Drone Leader-Follower V-Formation Animation + Live Error Plot
% Case Study: Five autonomous quadcopters take off from scattered positions
% and assemble into an aerodynamic V-formation (Strong Formation Control),
% with Drone 1 acting as the Leader at the apex and lateral coordination
% across wingmen.
%
% Features:
%   - Pure MATLAB (ode45 + interp1 + standard plotting), zero extra toolboxes
%   - Left Panel : 2D drone swarm arena with trajectory trails & live comm links
%   - Right Panel: Real-time Formation Error norm ||e(t)||_2 (meters)
%   - Automatically exports an animated GIF & high-res final PNG to assets/

clear; clc; close all;

% Automatically add functions/ folder to the MATLAB path
scriptDir = fileparts(mfilename('fullpath'));
rootDir   = fileparts(scriptDir);
addpath(fullfile(rootDir, 'functions'));

%% Communication Topology & V-Formation Configuration (5 Drones)
% Directed Spanning Tree rooted at Drone 1 (Leader) + lateral wing coordination:
%   - Drone 1 (Leader) : tracks the apex target directly
%   - Drones 2 & 3     : follow Drone 1 and coordinate laterally (inner wings)
%   - Drones 4 & 5     : follow Drones 2 & 3 and coordinate laterally (outer wings)
L = [
     1,  0,  0,  0,  0;   % Drone 1 (Leader)
    -1,  2, -1,  0,  0;   % Drone 2 (Inner Left Wing)
    -1, -1,  2,  0,  0;   % Drone 3 (Inner Right Wing)
     0, -1,  0,  2, -1;   % Drone 4 (Outer Left Wing)
     0,  0, -1, -1,  2    % Drone 5 (Outer Right Wing)
];

% Active communication link pairs for visualization
commLinks = [1 2; 1 3; 2 3; 2 4; 3 5; 4 5];

% Scattered initial positions in 2D airspace (meters)
x0 = [ 2.0;  1.0; 18.0;  3.5; 17.0];
y0 = [ 2.0; 11.0;  3.0; 15.0; 14.0];

% Target V-Formation coordinates (meters)
%   Order: [D1(Apex), D2(Inner Left), D3(Inner Right), D4(Outer Left), D5(Outer Right)]
x_ref = [10.0;  8.0; 12.0;  6.0; 14.0];
y_ref = [13.0; 10.0; 10.0;  7.0;  7.0];
vOrder = [4 2 1 3 5]; % Polyline order to outline the V-shape

%% Numerical Integration (ode45) & Uniform Resampling (interp1)
tspan = [0 10];
[t_ode, x_ode] = ode45(@(t, x) formation_dynamics(t, x, L, x_ref), tspan, x0);
[~,     y_ode] = ode45(@(t, y) formation_dynamics(t, y, L, y_ref), t_ode, y0);

nFrames = 80;
t_anim  = linspace(tspan(1), tspan(2), nFrames)';
x_anim  = interp1(t_ode, x_ode, t_anim, 'pchip');
y_anim  = interp1(t_ode, y_ode, t_anim, 'pchip');

% Compute total formation error norm ||e(t)||_2 at each frame (meters)
err_x = x_anim - x_ref';
err_y = y_anim - y_ref';
err_norm = sqrt(sum(err_x.^2 + err_y.^2, 2));

%% Dual-Panel Animation Figure Setup
colors = [
    0.85 0.10 0.10;  % Drone 1 (Leader) - Red
    0.00 0.45 0.74;  % Drone 2 - Blue
    0.20 0.65 0.32;  % Drone 3 - Green
    0.93 0.55 0.10;  % Drone 4 - Orange
    0.49 0.18 0.56   % Drone 5 - Purple
];
droneNames = {'D1 (Leader)', 'D2', 'D3', 'D4', 'D5'};

fig = figure('Color', 'w', 'Position', [80, 90, 1280, 560], ...
             'Name', '5-Drone Swarm V-Formation Demo');
if exist('theme', 'file')
    theme(fig, 'light');
end

% --- Left Panel: 2D Airspace ---
ax1 = subplot(1, 2, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on'); axis(ax1, 'equal');
xlim(ax1, [0 20]); ylim(ax1, [0 17]);
xlabel(ax1, 'X Position (m)', 'FontSize', 10);
ylabel(ax1, 'Y Position (m)', 'FontSize', 10);

% Target V-formation outline & markers
hTargetV = plot(ax1, x_ref(vOrder), y_ref(vOrder), '--', 'Color', [0.65 0.65 0.65], 'LineWidth', 1.8);
plot(ax1, x_ref, y_ref, 'x', 'Color', [0.4 0.4 0.4], 'MarkerSize', 9, 'LineWidth', 1.6);
hInit = plot(ax1, x0, y0, 'ok', 'MarkerFaceColor', 'w', 'MarkerSize', 6, 'LineWidth', 1.2);

% Initialize dynamic graphic handles (comm links, trails, drone markers, labels)
hLinks = gobjects(size(commLinks, 1), 1);
for k = 1:size(commLinks, 1)
    hLinks(k) = plot(ax1, [NaN NaN], [NaN NaN], ':', 'Color', [0.25 0.55 0.80], 'LineWidth', 1.4);
end

hTrails  = gobjects(5, 1);
hMarkers = gobjects(5, 1);
hLabels  = gobjects(5, 1);
for i = 1:5
    hTrails(i) = plot(ax1, x_anim(1, i), y_anim(1, i), '-', 'Color', colors(i, :), 'LineWidth', 1.6);
    if i == 1
        hMarkers(i) = plot(ax1, x_anim(1, i), y_anim(1, i), 'p', 'Color', 'k', ...
                           'MarkerFaceColor', colors(i, :), 'MarkerSize', 14, 'LineWidth', 1.0);
    else
        hMarkers(i) = plot(ax1, x_anim(1, i), y_anim(1, i), 'o', 'Color', 'k', ...
                           'MarkerFaceColor', colors(i, :), 'MarkerSize', 9, 'LineWidth', 1.0);
    end
    hLabels(i) = text(ax1, x_anim(1, i) + 0.35, y_anim(1, i) + 0.35, droneNames{i}, ...
                      'FontSize', 8.5, 'FontWeight', 'bold', 'Color', colors(i, :));
end
legend(ax1, [hInit, hTargetV, hLinks(1), hMarkers(1), hMarkers(2)], ...
       {'Initial Position', 'Target V-Formation', 'Comm Links', 'Leader (D1)', 'Followers (D2-D5)'}, ...
       'Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 3, 'FontSize', 8.5);

% --- Right Panel: Live Formation Error ---
ax2 = subplot(1, 2, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
xlim(ax2, [tspan(1) tspan(2)]);
ylim(ax2, [0 ceil(err_norm(1) * 1.1)]);
xlabel(ax2, 'Time (s)', 'FontSize', 10);
ylabel(ax2, 'Formation Error Norm, ||e(t)||_2 (m)', 'FontSize', 10);
title(ax2, 'Formation Error Convergence (Real-Time)', 'FontSize', 11, 'FontWeight', 'bold');

yline(ax2, 0.2, '--g', 'Convergence Threshold (0.2 m)', 'LineWidth', 1.4, ...
      'LabelHorizontalAlignment', 'right', 'FontSize', 8.5);
hErrLine = plot(ax2, t_anim(1), err_norm(1), '-', 'Color', [0.00 0.45 0.74], 'LineWidth', 2.4);
hErrDot  = plot(ax2, t_anim(1), err_norm(1), 'o', 'Color', 'k', ...
                'MarkerFaceColor', [0.85 0.10 0.10], 'MarkerSize', 8);
hErrText = text(ax2, tspan(2)*0.52, err_norm(1)*0.88, '', ...
                'FontSize', 10, 'FontWeight', 'bold', ...
                'BackgroundColor', [0.96 0.97 1.0], 'EdgeColor', [0.7 0.75 0.85], 'Margin', 5);

sgtitle('Strong Formation Control Simulation: 5-Drone Swarm V-Formation', ...
        'FontSize', 13, 'FontWeight', 'bold');

%% Run Animation & Export GIF to assets/
assetsDir = fullfile(rootDir, 'assets');
if ~exist(assetsDir, 'dir')
    mkdir(assetsDir);
end
gifPath = fullfile(assetsDir, 'drone_v_formation.gif');

for k = 1:nFrames
    % Update dynamic communication links
    for c = 1:size(commLinks, 1)
        u = commLinks(c, 1);
        v = commLinks(c, 2);
        set(hLinks(c), 'XData', [x_anim(k, u), x_anim(k, v)], ...
                       'YData', [y_anim(k, u), y_anim(k, v)]);
    end

    % Update trails, drone positions, and labels
    for i = 1:5
        set(hTrails(i),  'XData', x_anim(1:k, i), 'YData', y_anim(1:k, i));
        set(hMarkers(i), 'XData', x_anim(k, i),   'YData', y_anim(k, i));
        set(hLabels(i),  'Position', [x_anim(k, i) + 0.35, y_anim(k, i) + 0.35, 0]);
    end
    title(ax1, sprintf('2D Drone Swarm Airspace (t = %.2f s)', t_anim(k)), ...
          'FontSize', 11, 'FontWeight', 'bold');

    % Update live error plot
    set(hErrLine, 'XData', t_anim(1:k), 'YData', err_norm(1:k));
    set(hErrDot,  'XData', t_anim(k),   'YData', err_norm(k));
    set(hErrText, 'String', sprintf('Time: %.2f s\nError ||e||_2: %.2f m', ...
                                    t_anim(k), err_norm(k)));

    drawnow;

    % Write current frame to GIF
    frame = getframe(fig);
    im    = frame2im(frame);
    [imind, cm] = rgb2ind(im, 256);
    if k == 1
        imwrite(imind, cm, gifPath, 'gif', 'LoopCount', Inf, 'DelayTime', 0.06);
    elseif k == nFrames
        imwrite(imind, cm, gifPath, 'gif', 'WriteMode', 'append', 'DelayTime', 1.5);
    else
        imwrite(imind, cm, gifPath, 'gif', 'WriteMode', 'append', 'DelayTime', 0.06);
    end
end

% Save high-resolution final snapshot PNG
pngPath = fullfile(assetsDir, 'drone_v_formation_final.png');
exportgraphics(fig, pngPath, 'Resolution', 200);
fprintf('Animated GIF saved to  : %s\n', gifPath);
fprintf('Final PNG saved to     : %s\n', pngPath);
