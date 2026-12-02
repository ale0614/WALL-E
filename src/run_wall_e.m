function [ok, message, movements] = run_wall_e(latitude, longitude, radius, video_file)

if nargin < 4
    video_file = '';
end

%Assume the circle fails until it is drawn
ok = false;
movements = [];
%Define the fixed sphere and robot parameters
center = [0 0.55 0.35];
base_position = [0 0 0];  
rad_sphere = 0.15;               
N = 120;                   

%Basic check to obtain correct inputs from the user
if ~isscalar(latitude) || ~isscalar(longitude) || ~isscalar(radius) || any(isnan([latitude longitude radius]))
    message = 'Latitude, longitude and radius need to be single numbers.';
    return;
end
if radius <= 0 || radius >= rad_sphere
    message = sprintf('The radius must be between 0 and %.3f m (the sphere radius).', rad_sphere);
    return;
end

%Convert latitude and longitude into the direction from the sphere center to the circle center
m = [cosd(latitude)*cosd(longitude), cosd(latitude)*sind(longitude), sind(latitude)];

%Calculate the distance from the sphere center to the plane of the circle
h = sqrt(rad_sphere^2 - radius^2);

%Check in advance that the robot can draw this circle (reach, tool orientation and smooth motion), so the GUI refuses circles that cannot be drawn
[can_draw, check_message] = check_circle(latitude, longitude, radius);
if ~can_draw
    message = check_message;
    return;
end

try
    %Build the robot
    wall_e = build(base_position);

    %Generate the trajectory
    [transformations, pts] = make_circle(center, rad_sphere, m, h, N);

    %Find best starting configuration and calculate the inverse kinematics
    init_joints = start_config(wall_e, transformations);
    movements   = Inverse_Kinematics(wall_e, init_joints, transformations);

    %Make sure the motion is smooth: no joint may jump between two points
    biggest_step = rad2deg(max(max(abs(diff(movements,1,1)))));
    if biggest_step > 20
        error('the motion would not be smooth (a joint would change by %.0f deg between two points).', biggest_step);
    end

catch ME
    %If the robot cannot reach the circle, return the error message
    %instead of crashing, so the GUI can show it to the user
    movements = [];
    message = sprintf('The robot could not draw this circle because %s', ME.message);
    fprintf('%s\n', message);
    return;
end

%Calls to obtain results and animate the robot
results(wall_e, movements, transformations, center, rad_sphere);
animate_wall_e(wall_e, movements, center, rad_sphere, pts, video_file);

%Return the message showing that the circle was drawn
ok = true;
message = sprintf('The circle was drawn at latitude = %.2f deg, longitude = %.2f deg with radius = %.3f m.', latitude, longitude, radius);
fprintf('%s\n', message);

end

