

% MEMBER 2: SYSTEM DYNAMICS AND MATLAB SIMULATION
% Optimization technique used by Member 3: Genetic Algorithm


clc;
clear;
close all;


% QUESTION 1: DEFINE TRAFFIC MODEL PARAMETERS


% Traffic arrival rates (vehicles per minute)

arrivalRates = [12; 10; 9; 11];

% Directions:
% 1 = North
% 2 = South
% 3 = East
% 4 = West

% Vehicle speed (km/h)

vehicleSpeeds = [40; 40; 35; 35];

% Maximum queue capacities (vehicles)

queueCapacity = [50; 50; 50; 50];

% Initial queue lengths

initialQueues = [10; 8; 12; 7];

% Maximum vehicle departure rate (vehicles per second)

serviceRate = [0.5; 0.5; 0.45; 0.45];

% Simulation duration (seconds)

simulationTime = 1800;

% Time step (seconds)

dt = 1;

% Yellow light duration (seconds)

yellowTime = 3;

% Initial fixed green light durations

% Phase 1: North-South
% Phase 2: East-West

initialGreen = [30; 30];

% Display traffic parameters

disp('TRAFFIC MODEL PARAMETERS');

TrafficParameters = table( ...
    arrivalRates, ...
    vehicleSpeeds, ...
    queueCapacity, ...
    initialQueues, ...
    'VariableNames', ...
    {'ArrivalRate','Speed','QueueCapacity','InitialQueue'}, ...
    'RowNames', {'North','South','East','West'});

disp(TrafficParameters);


% QUESTION 2: INITIALIZE SIMULATION VARIABLES


% Run simulation using initial fixed timings

[baseline, results] = simulateTraffic( ...
    initialGreen, ...
    arrivalRates, ...
    serviceRate, ...
    initialQueues, ...
    queueCapacity, ...
    simulationTime, ...
    dt, ...
    yellowTime);

disp('BASELINE SIMULATION RESULTS');

fprintf('Average waiting time: %.2f seconds\n', ...
    baseline.averageWaitingTime);

fprintf('Total vehicles arrived: %d\n', ...
    baseline.totalArrivals);

fprintf('Total vehicles departed: %d\n', ...
    baseline.totalDepartures);

fprintf('Remaining vehicles: %d\n', ...
    sum(baseline.finalQueues));



% QUESTION 3: DISPLAY QUEUE LENGTHS


time = (0:simulationTime-1) * dt;

figure;

plot(time, results.queueHistory(1,:), 'LineWidth', 1.5);
hold on;

plot(time, results.queueHistory(2,:), 'LineWidth', 1.5);

plot(time, results.queueHistory(3,:), 'LineWidth', 1.5);

plot(time, results.queueHistory(4,:), 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Number of Vehicles');

title('Vehicle Queue Lengths - Fixed Traffic Light Timings');

legend('North','South','East','West');

grid on;


% QUESTION 4: DISPLAY TRAFFIC ARRIVALS AND DEPARTURES

figure;

subplot(2,1,1);

plot(time, results.arrivalHistory, 'LineWidth', 1.2);

xlabel('Time (seconds)');
ylabel('Vehicles Arriving');

title('Vehicle Arrival Rates');

legend('North','South','East','West');

grid on;

subplot(2,1,2);

plot(time, results.departureHistory, 'LineWidth', 1.2);

xlabel('Time (seconds)');
ylabel('Vehicles Departing');

title('Vehicle Departure Rates');

legend('North','South','East','West');

grid on;


% QUESTION 5: DISPLAY TRAFFIC LIGHT SIGNALS


figure;

stairs(time, results.signalHistory(1,:), 'LineWidth', 1.5);
hold on;

stairs(time, results.signalHistory(2,:), 'LineWidth', 1.5);

xlabel('Time (seconds)');
ylabel('Traffic Light Status');

title('Traffic Light Signal Operation');

legend('North-South Phase','East-West Phase');

yticks([0 1]);
yticklabels({'Red/Yellow','Green'});

grid on;



% QUESTION 6: DISPLAY AVERAGE WAITING TIME


figure;

bar(baseline.waitingTimeByDirection);

xlabel('Traffic Direction');

ylabel('Average Waiting Time (seconds)');

title('Average Waiting Time Per Direction');

xticklabels({'North','South','East','West'});

grid on;



% QUESTION 7: FUNCTION FOR TRAFFIC SIMULATION


function [metrics, results] = simulateTraffic( ...
    greenTimes, arrivalRates, serviceRate, ...
    initialQueues, queueCapacity, ...
    simulationTime, dt, yellowTime)

    % Number of traffic directions

    directions = 4;

    % Initialize queue lengths

    queues = initialQueues;

    % Initialize fractional arrival accumulators

    arrivalAccumulator = zeros(directions,1);

    % Initialize total waiting time

    totalWaiting = zeros(directions,1);

    % Initialize arrival and departure totals

    totalArrivals = zeros(directions,1);

    totalDepartures = zeros(directions,1);

    % Store simulation history

    queueHistory = zeros(directions,simulationTime);

    arrivalHistory = zeros(directions,simulationTime);

    departureHistory = zeros(directions,simulationTime);

    signalHistory = zeros(2,simulationTime);

    % Calculate traffic light cycle

    cycleLength = sum(greenTimes) + 2*yellowTime;

    % Simulation loop

    for t = 1:simulationTime

        % Determine position within traffic light cycle

        cyclePosition = mod((t-1)*dt,cycleLength);

        % Determine which phase is active

        if cyclePosition < greenTimes(1)

            % North-South GREEN

            greenNS = true;
            greenEW = false;

        elseif cyclePosition < greenTimes(1) + yellowTime

            % North-South YELLOW

            greenNS = false;
            greenEW = false;

        elseif cyclePosition < greenTimes(1) + ...
                yellowTime + greenTimes(2)

            % East-West GREEN

            greenNS = false;
            greenEW = true;

        else

            % East-West YELLOW

            greenNS = false;
            greenEW = false;

        end

        % Record traffic light status

        signalHistory(1,t) = greenNS;
        signalHistory(2,t) = greenEW;

        % Generate vehicle arrivals

        arrivalAccumulator = arrivalAccumulator + ...
            (arrivalRates/60)*dt;

        arrivals = floor(arrivalAccumulator);

        arrivalAccumulator = arrivalAccumulator - arrivals;

        % Update total arrivals

        totalArrivals = totalArrivals + arrivals;

        % Determine vehicle departures

        departures = zeros(directions,1);

        % North-South traffic phase

        if greenNS

            departures(1) = min( ...
                queues(1) + arrivals(1), ...
                serviceRate(1)*dt);

            departures(2) = min( ...
                queues(2) + arrivals(2), ...
                serviceRate(2)*dt);

        end

        % East-West traffic phase

        if greenEW

            departures(3) = min( ...
                queues(3) + arrivals(3), ...
                serviceRate(3)*dt);

            departures(4) = min( ...
                queues(4) + arrivals(4), ...
                serviceRate(4)*dt);

        end

        % Update queue lengths

        queues = queues + arrivals - departures;

        % Prevent negative queue lengths

        queues = max(queues,0);

        % Apply queue capacity

        queues = min(queues,queueCapacity);

        % Accumulate waiting time

        totalWaiting = totalWaiting + queues*dt;

        % Update total departures

        totalDepartures = totalDepartures + departures;

        % Store results

        queueHistory(:,t) = queues;

        arrivalHistory(:,t) = arrivals;

        departureHistory(:,t) = departures;

    end

    % Calculate average waiting time

    waitingTimeByDirection = totalWaiting ./ ...
        max(totalArrivals,1);

    % Calculate overall average waiting time

    averageWaitingTime = sum(totalWaiting) / ...
        max(sum(totalArrivals),1);

    % Store performance measures

    metrics.averageWaitingTime = averageWaitingTime;

    metrics.waitingTimeByDirection = waitingTimeByDirection;

    metrics.totalArrivals = sum(totalArrivals);

    metrics.totalDepartures = sum(totalDepartures);

    metrics.finalQueues = queues;

    metrics.totalWaiting = sum(totalWaiting);

    % Store simulation histories

    results.queueHistory = queueHistory;

    results.arrivalHistory = arrivalHistory;

    results.departureHistory = departureHistory;

    results.signalHistory = signalHistory;

end