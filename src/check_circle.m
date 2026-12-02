function [ok, message, reason] = check_circle(latitude, longitude, radius)
% Quickly decides whether the UR5e can draw a circle on the sphere.

center = [0 0.55 0.35];      % sphere center
base_position = [0 0 0];     % robot base
rad_sphere = 0.15;           % sphere radius
reach = 0.850;               % UR5e reach
N = 120;                     % number of points on the circle
max_step_deg = 15;           % largest joint change allowed between two points (deg)
joint_limit = 2*pi;          % every joint is limited to +/-360 deg

ok = false; reason = '';

% Check that the inputs are valid numbers inside their ranges
if ~isnumeric(latitude) || ~isnumeric(longitude) || ~isnumeric(radius) || ...
        ~isscalar(latitude) || ~isscalar(longitude) || ~isscalar(radius) || ...
        any(isnan([latitude longitude radius]))
    reason = 'input';
    message = 'Latitude, longitude and radius need to be single numbers.';
    return;
end
if latitude < -90 || latitude > 90 || longitude < -180 || longitude > 180
    reason = 'input';
    message = 'Latitude must be between -90 and 90 deg and longitude between -180 and 180 deg.';
    return;
end
if radius <= 0 || radius >= rad_sphere
    reason = 'input';
    message = sprintf('The radius must be between 0 and %.3f m (the sphere radius).', rad_sphere);
    return;
end

% Build the robot and the circle exactly as run_wall_e does
wall_e = build(base_position);
m = [cosd(latitude)*cosd(longitude), cosd(latitude)*sind(longitude), sind(latitude)];
h = sqrt(rad_sphere^2 - radius^2);
[poses, pts] = make_circle(center, rad_sphere, m, h, N);

% Reach: the farthest point of the circle must be within the robot's reach
farthest = max(sqrt(sum((pts - base_position).^2, 2)));
if farthest > reach
    reason = 'reach';
    message = sprintf('The circle is out of reach: its farthest point is %.2f m from the base and the robot reaches %.2f m.', farthest, reach);
    return;
end

% Inverse kinematics: get every closed-form solution at every point of the circle
solutions = cell(N,1);
for i = 1:N
    solutions{i} = ur5e_analytic_IK(wall_e, poses(:,:,i));
    if isempty(solutions{i})
        reason = 'ik';
        message = 'The robot cannot hold its tool along the sphere''s normal at some points of this circle (no inverse kinematics solution).';
        return;
    end
end

% Follow each possible starting solution along the circle, always taking the solution closest to the previous one, and see if any of them gives a smooth path
for k = 1:size(solutions{1},1)
    q_prev = solutions{1}(k,:);
    path_ok = true;
    for i = 2:N
        %Shift each candidate by multiples of 2*pi to be closest to the previous joints
        candidates = q_prev + mod(solutions{i} - q_prev + pi, 2*pi) - pi;
        %Largest joint change of each candidate, then keep the smallest one
        steps = max(abs(candidates - q_prev), [], 2);
        [step, best] = min(steps);
        if rad2deg(step) > max_step_deg || any(abs(candidates(best,:)) > joint_limit)
            path_ok = false;
            break;
        end
        q_prev = candidates(best,:);
    end
    if path_ok
        ok = true;
        message = 'The robot can draw this circle.';
        return;
    end
end

reason = 'path';
message = 'No smooth joint motion exists for this circle: the arm would have to jump between joint configurations (singularity or joint limit).';
end
