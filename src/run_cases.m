%% Draws the test cases for the report and records one video per case
%  Each row of cases is [latitude (deg), longitude (deg), radius (m)]. The cases differ in location and size so the robot's motion is clearly different.
clear; clc; close all;
addpath(fileparts(mfilename('fullpath')));

cases = [ -30  -45  0.11;    % 1: large circle, lower front-right of the sphere
           45  -90  0.07;    % 2: medium circle near the top of the sphere
            0  180  0.07;    % 3: medium circle on the left side of the sphere
          -30   90  0.07;    % 4: circle on the far side of the sphere
          -60  -90  0.03 ];  % 5: small circle near the bottom of the sphere

for k = 1:size(cases,1)
    close all;
    fprintf('\n===== Case %d: latitude %.0f, longitude %.0f, radius %.2f =====\n', k, cases(k,:));
    [ok, message] = run_wall_e(cases(k,1), cases(k,2), cases(k,3), sprintf('case%d.mp4', k));
    fprintf('%s\n', message);
    if ok
        %Save the last frame of the animation for the report
        saveas(gcf, sprintf('case%d_final.png', k));
    end
end
