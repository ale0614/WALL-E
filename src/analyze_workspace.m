%  Finds which circles the UR5e can draw on the sphere
%  Scans latitude, longitude and radius with check_circle and shows where the robot can and cannot draw
clear; clc; close all;
addpath(fileparts(mfilename('fullpath')));

% Grid of circle centers and radii to test
lats = -90:15:90;
lons = -180:15:165;
radii = [0.03 0.05 0.07 0.09 0.11 0.13];

% Result codes: 0 = can be drawn, 1 = out of reach, 2 = no IK solution, 3 = no smooth path
names = {'can be drawn', 'out of reach', 'no IK solution', 'no smooth path'};
result = zeros(numel(lats), numel(lons), numel(radii));

% Test every combination
for k = 1:numel(radii)
    for i = 1:numel(lats)
        for j = 1:numel(lons)
            [ok, ~, reason] = check_circle(lats(i), lons(j), radii(k));
            if ~ok
                result(i,j,k) = find(strcmp(reason, {'reach','ik','path'}));
            end
        end
    end
    fprintf('Radius %.2f m done\n', radii(k));
end

% Print how many circle centers work for each radius
fprintf('\nRadius (m) | can be drawn | out of reach | no IK solution | no smooth path\n');
for k = 1:numel(radii)
    counts = arrayfun(@(code) sum(sum(result(:,:,k) == code)), 0:3);
    fprintf('   %.2f    |  %3d (%2.0f%%)   |     %3d      |      %3d       |      %3d\n', ...
        radii(k), counts(1), 100*counts(1)/numel(result(:,:,k)), counts(2), counts(3), counts(4));
end

% Largest radius that works for each center (all smaller radii must work too)
rmax = zeros(numel(lats), numel(lons));
for i = 1:numel(lats)
    for j = 1:numel(lons)
        for k = 1:numel(radii)
            if result(i,j,k) ~= 0, break; end
            rmax(i,j) = radii(k);
        end
    end
end

% Point of the sphere that is closest to the robot, to mark on the maps
v = [0 0 0] - [0 0.55 0.35];
near_lat = asind(v(3)/norm(v));
near_lon = atan2d(v(2), v(1));

% One map per radius showing where the robot can draw
cmap = [0.20 0.70 0.30; 0.60 0.60 0.60; 0.85 0.30 0.30; 0.95 0.65 0.20];
fig1 = figure('Position', [50 50 1300 700]);
for k = 1:numel(radii)
    subplot(2,3,k);
    imagesc(lons, lats, result(:,:,k), [0 3]);
    set(gca, 'YDir', 'normal'); colormap(cmap); hold on;
    plot(near_lon, near_lat, 'kp', 'MarkerFaceColor', 'w', 'MarkerSize', 10);
    xlabel('Longitude (deg)'); ylabel('Latitude (deg)');
    title(sprintf('Circle radius %.2f m', radii(k)));
end
cb = colorbar('Position', [0.94 0.3 0.015 0.4]);
cb.Ticks = [0.375 1.125 1.875 2.625]; cb.TickLabels = names;
sgtitle('Where the UR5e can draw (star = point of the sphere nearest the robot)');

% Largest radius that works at each center
fig2 = figure('Position', [100 100 700 450]);
imagesc(lons, lats, rmax); set(gca, 'YDir', 'normal'); hold on;
plot(near_lon, near_lat, 'kp', 'MarkerFaceColor', 'w', 'MarkerSize', 10);
colorbar; xlabel('Longitude (deg)'); ylabel('Latitude (deg)');
title('Largest radius (m) that can always be drawn at each center');

% Save the figures and the data
saveas(fig1, 'workspace_feasible.png');
saveas(fig2, 'workspace_rmax.png');
save('workspace_analysis.mat', 'lats', 'lons', 'radii', 'result', 'rmax');
fprintf('\nSaved workspace_feasible.png, workspace_rmax.png and workspace_analysis.mat\n');
