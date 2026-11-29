%%  MEMBER 4: VISUALIZATION & ANALYSIS
% Generates comparative plots for queue lengths, waiting times, and
% before-vs-after optimization metrics over a 30-minute simulation (1800 s).

clc;
clear;
close all;

%% 1. TRAFFIC MODEL PARAMETERS & SIGNAL TIMINGS
directions = {'North', 'South', 'East', 'West'};

% Arrival rates (12, 10, 15, 13 veh/min -> converted to veh/s)
arrivalRate = [12, 10, 15, 13] ./ 60;

% Two lanes per approach * 1800 veh/hr/lane = 3600 veh/hr -> 1.0 veh/s
numberOfLanes = [2, 2, 2, 2];
saturationFlowPerLane = [1800, 1800, 1800, 1800];
approachCapacity = numberOfLanes .* saturationFlowPerLane;
dischargeRate = approachCapacity ./ 3600;

% Initial queues and physical storage limits (vehicles)
initialQueue = [8, 6, 12, 10];
maxQueue     = [30, 30, 30, 30];

% Signal clearance and simulation settings
yellowTime = 3;      % seconds per phase
allRedTime = 1;      % seconds per phase
simTime    = 1800;   % 30-minute simulation (seconds)
dt         = 1;      % 1-second time step
t          = (1:round(simTime/dt))' * dt;

% Timings: [North-South Green, East-West Green]
baselineGreen  = [35, 25]; % Cycle = 68 s
optimizedGreen = [18, 35]; % Cycle = 61 s

%% 2. RUN BASELINE AND OPTIMIZED SIMULATIONS
base = runIntersectionSim(baselineGreen, arrivalRate, dischargeRate, ...
    initialQueue, maxQueue, yellowTime, allRedTime, simTime, dt);

opt = runIntersectionSim(optimizedGreen, arrivalRate, dischargeRate, ...
    initialQueue, maxQueue, yellowTime, allRedTime, simTime, dt);

%% 3. CALCULATE PERCENTAGE REDUCTIONS
waitReductionPct   = 100 * (base.meanDelay - opt.meanDelay) / base.meanDelay;
queueReductionPct  = 100 * (base.avgTotalQueue - opt.avgTotalQueue) / base.avgTotalQueue;
finalQReductionPct = 100 * (sum(base.finalQueue) - sum(opt.finalQueue)) / sum(base.finalQueue);

fprintf('\n=== MEMBER 4 QUANTITATIVE ANALYSIS ===\n');
fprintf('Baseline Mean Waiting Time:      %.2f s/veh\n', base.meanDelay);
fprintf('Optimized Mean Waiting Time:     %.2f s/veh\n', opt.meanDelay);
fprintf('Waiting Time Reduction:          %.2f%%\n', waitReductionPct);
fprintf('Average Total Queue Reduction:   %.2f%%\n', queueReductionPct);
fprintf('Final Residual Queue Reduction:  %.2f%%\n', finalQReductionPct);
fprintf('Baseline Final Queue (N,S,E,W):  %.2f, %.2f, %.2f, %.2f (Total: %.2f)\n', ...
    base.finalQueue(1), base.finalQueue(2), base.finalQueue(3), base.finalQueue(4), sum(base.finalQueue));
fprintf('Optimized Final Queue (N,S,E,W): %.2f, %.2f, %.2f, %.2f (Total: %.2f)\n', ...
    opt.finalQueue(1), opt.finalQueue(2), opt.finalQueue(3), opt.finalQueue(4), sum(opt.finalQueue));

%% 4. FIGURE 1: QUEUE LENGTHS OVER TIME BY APPROACH (2x2 SUBPLOTS)
figure('Name', 'Queue Lengths Over Time by Approach', 'Color', 'w', 'Position', [100, 100, 960, 620]);
for i = 1:4
    subplot(2, 2, i);
    plot(t, base.queueHistory(:, i), 'Color', [0.80, 0.25, 0.25], 'LineWidth', 1.3);
    hold on;
    plot(t, opt.queueHistory(:, i), 'Color', [0.12, 0.47, 0.71], 'LineWidth', 1.4);
    yline(maxQueue(i), '--k', 'Max Storage (30)', 'LineWidth', 1.0, 'LabelHorizontalAlignment', 'left');
    title(sprintf('%s Approach (%.0f veh/min)', directions{i}, arrivalRate(i)*60), 'FontWeight', 'bold');
    xlabel('Time (seconds)');
    ylabel('Queue Length (vehicles)');
    ylim([0, 34]);
    grid on;
    if i == 1
        legend('Baseline [35s NS, 25s EW]', 'GA Optimized [18s NS, 35s EW]', 'Location', 'northeast');
    end
end
sgtitle('Directional Queue Trajectories: Baseline vs. GA-Optimized', 'FontSize', 13, 'FontWeight', 'bold');

%% 5. FIGURE 2: TOTAL INTERSECTION QUEUE OVER TIME
figure('Name', 'Total Intersection Queue', 'Color', 'w', 'Position', [140, 140, 860, 420]);
plot(t, sum(base.queueHistory, 2), 'Color', [0.80, 0.25, 0.25], 'LineWidth', 1.4);
hold on;
plot(t, sum(opt.queueHistory, 2), 'Color', [0.12, 0.47, 0.71], 'LineWidth', 1.5);
yline(base.avgTotalQueue, ':r', sprintf('Baseline Mean = %.2f veh', base.avgTotalQueue), 'LineWidth', 1.2);
yline(opt.avgTotalQueue, ':b', sprintf('Optimized Mean = %.2f veh', opt.avgTotalQueue), 'LineWidth', 1.2);
title('Total Intersection Queue Length Over Time', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('Time (seconds)');
ylabel('Total Queued Vehicles');
legend('Baseline Total Queue', 'GA-Optimized Total Queue', 'Location', 'northeast');
grid on;

%% 6. FIGURE 3: AVERAGE WAITING TIME & APPROACH QUEUE COMPARISON
figure('Name', 'Waiting Time and Queue Comparison', 'Color', 'w', 'Position', [180, 180, 920, 410]);

subplot(1, 2, 1);
b1 = bar([base.meanDelay, opt.meanDelay], 0.5);
b1.FaceColor = 'flat';
b1.CData(1, :) = [0.80, 0.25, 0.25];
b1.CData(2, :) = [0.12, 0.47, 0.71];
set(gca, 'XTickLabel', {'Baseline [35, 25]', 'GA Optimized [18, 35]'}, 'FontWeight', 'bold');
ylabel('Mean Waiting Time (s/vehicle)');
title(sprintf('Average Waiting Time (-%.2f%% Reduction)', waitReductionPct));
ylim([0, 18]);
grid on;
text(1, base.meanDelay + 0.5, sprintf('%.2f s', base.meanDelay), 'HorizontalAlignment', 'center', 'FontWeight', 'bold');
text(2, opt.meanDelay + 0.5,  sprintf('%.2f s', opt.meanDelay),  'HorizontalAlignment', 'center', 'FontWeight', 'bold');

subplot(1, 2, 2);
dirAvgData = [mean(base.queueHistory, 1); mean(opt.queueHistory, 1)]';
b2 = bar(dirAvgData, 'grouped');
b2(1).FaceColor = [0.80, 0.25, 0.25];
b2(2).FaceColor = [0.12, 0.47, 0.71];
set(gca, 'XTickLabel', directions, 'FontWeight', 'bold');
ylabel('Average Queue Length (vehicles)');
title('Mean Queue Length by Direction');
legend('Baseline', 'GA Optimized', 'Location', 'northwest');
grid on;

%% LOCAL FUNCTION: FOUR-APPROACH DISCRETE-TIME QUEUE SIMULATION
function res = runIntersectionSim(greenTimes, arrRate, disRate, initQ, maxQ, Y, AR, simTime, dt)
    gNS = round(greenTimes(1));
    gEW = round(greenTimes(2));

    p1End   = gNS;
    p2Start = gNS + Y + AR;
    p2End   = p2Start + gEW;
    cycleLen = gNS + gEW + 2 * (Y + AR);

    steps = round(simTime / dt);
    q = initQ;
    qHist = zeros(steps, 4);

    qArea = 0;
    ovArea = 0;
    totArr = 0;

    for k = 1:steps
        cycleTime = mod((k - 1) * dt, cycleLen);

        arr = arrRate * dt;
        qBefore = q + arr;
        totArr = totArr + sum(arr);

        dep = zeros(1, 4);
        if cycleTime < p1End
            active = [1, 2]; % North & South green
        elseif cycleTime >= p2Start && cycleTime < p2End
            active = [3, 4]; % East & West green
        else
            active = [];     % Yellow / All-red clearance
        end

        if ~isempty(active)
            possibleDep = disRate(active) * dt;
            dep(active) = min(qBefore(active), possibleDep);
        end

        q = max(0, qBefore - dep);
        qHist(k, :) = q;

        qArea = qArea + sum(q) * dt;
        ovArea = ovArea + sum(max(0, q - maxQ)) * dt;
    end

    res.queueHistory  = qHist;
    res.finalQueue    = q;
    res.meanDelay     = qArea / max(sum(initQ) + totArr, eps);
    res.avgTotalQueue = qArea / simTime;
    res.overflowArea  = ovArea;
end