function run_demo()
%RUN_DEMO Run the public teaching model without any workspace parameters.
here = fileparts(mfilename('fullpath'));
output = fullfile(fileparts(here), 'demo_output');
if ~isfolder(output)
    mkdir(output);
end
name = 'mrs_demo';
file = fullfile(here, [name '.slx']);
if bdIsLoaded(name) && ~strcmp(get_param(name, 'FileName'), file)
    error('Close the other mrs_demo model first.');
end
open_system(file);

% Four command channels in percent. Other inputs are initial values.
dt = 0.05;
t = (0:1200)' * dt;
rudder = 32 * (t >= 9 & t < 26);
throttle = 57 * ones(size(t));
bucket = 68 * (t >= 44 & t < 50);
pulse = -37 * (t >= 30 & t < 35);
initial = zeros(numel(t), 4);  % surge, sway, yaw rate, heading (rad)
input = Simulink.SimulationInput(name);
input = input.setExternalInput([t rudder throttle bucket initial pulse]);
input = input.setModelParameter('Solver', 'ode1', 'FixedStep', '0.05', ...
    'StopTime', '60', 'SaveOutput', 'on', 'SaveFormat', 'Dataset', ...
    'OutputSaveName', 'yout', 'SaveTime', 'on', 'TimeSaveName', 'tout');
result = sim(input);
assert(numel(result.tout) == numel(t) && max(abs(result.tout(:)-t)) < 1e-8);
y = zeros(numel(t), 11);
for k = 1:11
    signal = result.yout.getElement(k);
    y(:, k) = signal.Values.Data(:);
end
assert(all(isfinite(y(:))), 'Non-finite output');
% Columns follow the model's root outport order.
north = y(:, 4);
east = y(:, 5);
yaw = unwrap(deg2rad(y(:, 10)));
trace = array2table([t north east yaw y(:, 1:3)], ...
    'VariableNames', {'t', 'north', 'east', 'yaw', 'u', 'v', 'r'});
writetable(trace, fullfile(output, 'simulink.csv'));
figure('Name', 'MarineRoboSim Demo');
subplot(1, 2, 1);
plot(east, north, 'LineWidth', 1.6);
axis equal; grid on; xlabel('East (m)'); ylabel('North (m)');
title('Simulink / NED track');
subplot(1, 2, 2);
plot(t, rad2deg(y(:, 3)), 'LineWidth', 1.6);
grid on; xlabel('Time (s)'); ylabel('Yaw rate (deg/s)');
title('Yaw response');
saveas(gcf, fullfile(output, 'simulink.png'));

reference = fullfile(output, 'pvs.csv');
if isfile(reference)
    pvs = readmatrix(reference, 'NumHeaderLines', 1);
    assert(isequal(size(pvs), [numel(t), 7]) && max(abs(pvs(:, 1)-t)) < 1e-8);
    % Compare velocities directly. PVS updates pose with the next velocity,
    % while ode1 uses the current velocity. Keep the raw position gap visible.
    delta = max(abs(y(:, 1:3) - pvs(:, 5:7)), [], 1);
    gap = hypot(north-pvs(:, 2), east-pvs(:, 3));
    fprintf('Max |du|, |dv|, |dr| = %.3g, %.3g, %.3g. Max track gap = %.4f m.\n', ...
        delta(1), delta(2), delta(3), max(gap));
    assert(all(delta < 1e-6), 'Velocity mismatch. Check input profiles and step size.');
end
end
