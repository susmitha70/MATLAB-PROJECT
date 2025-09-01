clc;
clear;
close all;

% Parameters
room_size = [10, 10]; % Room size in meters (length x width)
tx_power_dBm = 20; % Transmitter power in dBm
frequency = 2.4e9; % Frequency in Hz (2.4 GHz for Wi-Fi)
wavelength = 3e8 / frequency; % Wavelength
wall_loss_dB = 5; % Loss per wall in dB
num_obstacles = 3; % Number of obstacles
max_iterations = 100; % Max optimization iterations

% Generate random obstacles in the room
obstacles = rand(num_obstacles, 4) .* repmat([room_size(1), room_size(2), 1, 1], num_obstacles, 1);

% Receiver grid
[x, y] = meshgrid(0:0.5:room_size(1), 0:0.5:room_size(2));
rx_locations = [x(:), y(:)];

% Initial antenna position
tx_pos = [5, 5]; % Start at the center of the room

% Objective function: Signal strength maximization
objective = @(tx_pos) -evaluate_signal(tx_pos, rx_locations, room_size, obstacles, ...
    tx_power_dBm, wavelength, wall_loss_dB);

% Optimize antenna position
options = optimset('Display', 'iter');
try
    [opt_tx_pos, ~] = fminsearch(objective, tx_pos, options);
catch ME
    disp('Error during optimization:');
    disp(ME.message);
    opt_tx_pos = tx_pos; % Use the initial position as a fallback
end

% Check if the optimization produced a result
if isempty(opt_tx_pos)
    error('Optimization failed. No valid solution found.');
end

% Proceed with evaluating signal strength and plotting
signal_strength = evaluate_signal(opt_tx_pos, rx_locations, room_size, ...
    obstacles, tx_power_dBm, wavelength, wall_loss_dB);

% Plot results
figure;
signal_grid = reshape(signal_strength, size(x));
surf(x, y, signal_grid);
title('Optimized Signal Strength');

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Signal Strength (dBm)');
shading interp;
hold on;
plot3(opt_tx_pos(1), opt_tx_pos(2), max(signal_strength), 'r*', 'MarkerSize', 10, 'LineWidth', 2);
scatter3(obstacles(:, 1), obstacles(:, 2), max(signal_strength) * ones(size(obstacles, 1), 1), ...
    'filled', 'MarkerFaceColor', 'k');
legend('Signal Strength', 'Optimal TX Position', 'Obstacles');
grid on;

disp(['Optimal TX Position: ', mat2str(opt_tx_pos)]);

% Helper function: Signal strength evaluation
function signal_strength = evaluate_signal(tx_pos, rx_locations, room_size, obstacles, ...
    tx_power_dBm, wavelength, wall_loss_dB)

    % Initialize
    num_rx = size(rx_locations, 1);
    signal_strength = zeros(num_rx, 1);
    
    % Path loss model with wall losses
    for i = 1:num_rx
        rx_pos = rx_locations(i, :);
        distance = norm(tx_pos - rx_pos);
        
        if distance == 0
            signal_strength(i) = tx_power_dBm; % Avoid singularity
            continue;
        end
        
        % Calculate free-space path loss
        fspl_dB = 20 * log10(4 * pi * distance / wavelength);
        
        % Count walls crossed
        walls_crossed = sum(arrayfun(@(j) check_wall_crossing(tx_pos, rx_pos, obstacles(j, :)), ...
            1:size(obstacles, 1)));
        
        % Total loss
        total_loss = fspl_dB + walls_crossed * wall_loss_dB;
        
        % Signal strength
        signal_strength(i) = tx_power_dBm - total_loss;
    end
end

% Helper function: Check if a wall is crossed
function crossed = check_wall_crossing(tx_pos, rx_pos, wall)
    crossed = false;
    if tx_pos(1) < wall(1) && rx_pos(1) > wall(1) || tx_pos(1) > wall(1) && rx_pos(1) < wall(1)
        if tx_pos(2) < wall(2) && rx_pos(2) > wall(2) || tx_pos(2) > wall(2) && rx_pos(2) < wall(2)
            crossed = true;
        end
    end
end
