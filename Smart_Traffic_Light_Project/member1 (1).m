


 
%% SMART TRAFFIC LIGHT CONTROL - MEMBER 1
% System model, traffic data preparation and Genetic Algorithm optimization

%
% Queue balance:
% Q_i(k+1) = max(0, Q_i(k) + arrivals_i(k) - departures_i(k))
%
% GA decision variables:
% x(1) = North-South green time (seconds)
% x(2) = East-West green time (seconds)

clc;
clear;
close all;
rng(7,'twister');   % Makes the GA run reproducible

%% 1. TRAFFIC INPUT DATA
directions = {'North','South','East','West'};

% Assumed arrival rates (vehicles per minute)
arrivalRate = [12 10 15 13];

% Assumed average approach speeds (km/hour)
vehicleSpeed = [40 38 35 37];

% Assumed lanes and saturation flow
numberOfLanes = [2 2 2 2];
saturationFlowPerLane = [1800 1800 1800 1800];

% Approach discharge capacity (vehicles/hour and vehicles/second)
approachCapacity = numberOfLanes .* saturationFlowPerLane;
arrivalRatePerSecond = arrivalRate ./ 60;
dischargeRatePerSecond = approachCapacity ./ 3600;

% Initial queues and physical queue storage limits
initialQueue = [8 6 12 10];
maxQueue = [30 30 30 30];

fprintf('\nTRAFFIC INPUTS\n');
fprintf('%-10s %12s %12s %10s %14s %12s %12s\n', ...
    'Direction','Arrivals/min','Speed km/h','Lanes','Capacity/hr','Initial Q','Max Q');
for i = 1:4
    fprintf('%-10s %12.2f %12.1f %10.0f %14.0f %12.0f %12.0f\n', ...
        directions{i},arrivalRate(i),vehicleSpeed(i),numberOfLanes(i), ...
        approachCapacity(i),initialQueue(i),maxQueue(i));
end

%% 2. SIGNAL AND SIMULATION SETTINGS
yellowTime = 3;          % Yellow interval per phase (seconds)
allRedTime = 1;          % All-red clearance per phase (seconds)
simulationTime = 1800;   % 30-minute simulation
timeStep = 1;            % One-second time step

% Existing/baseline timing: [North-South, East-West]
baselineGreen = [35 25];
baselineCycle = sum(baselineGreen) + 2*(yellowTime + allRedTime);

fprintf('\nBaseline cycle length: %.0f seconds\n',baselineCycle);

%% 3. GENETIC ALGORITHM SETTINGS (NO TOOLBOX REQUIRED)
% Integer green times between 15 and 60 seconds.
% Cycle length = G_NS + G_EW + 8 and must be between 60 and 120 seconds.
lowerBound = [15 15];
upperBound = [60 60];

populationSize = 40;
numberOfGenerations = 60;
eliteCount = 4;
crossoverRate = 0.85;
mutationRate = 0.20;

% Create an initial population and repair every candidate to satisfy
% integer bounds and the cycle-length constraint.
population = zeros(populationSize,2);
for p = 1:populationSize
    candidate = lowerBound + rand(1,2).*(upperBound-lowerBound);
    population(p,:) = repairGreenTimes(candidate,lowerBound,upperBound);
end

fitness = zeros(populationSize,1);
for p = 1:populationSize
    fitness(p) = trafficFitness(population(p,:),arrivalRatePerSecond, ...
        dischargeRatePerSecond,initialQueue,maxQueue,yellowTime, ...
        allRedTime,simulationTime,timeStep);
end

bestFitnessHistory = zeros(numberOfGenerations,1);

fprintf('\nRunning the Genetic Algorithm (custom MATLAB implementation)...\n');

%% 4. RUN THE GENETIC ALGORITHM
for generation = 1:numberOfGenerations

    % Rank population from lowest (best) fitness to highest
    [fitness,order] = sort(fitness,'ascend');
    population = population(order,:);

    bestFitnessHistory(generation) = fitness(1);

    % Preserve the best candidates (elitism)
    newPopulation = zeros(populationSize,2);
    newPopulation(1:eliteCount,:) = population(1:eliteCount,:);

    nextIndex = eliteCount + 1;

    while nextIndex <= populationSize

        % Tournament selection: choose the better of two random candidates
        parent1 = tournamentSelect(population,fitness);
        parent2 = tournamentSelect(population,fitness);

        child1 = parent1;
        child2 = parent2;

        % Arithmetic crossover followed by integer/constraint repair
        if rand < crossoverRate
            alpha = rand;
            child1 = alpha.*parent1 + (1-alpha).*parent2;
            child2 = alpha.*parent2 + (1-alpha).*parent1;
        end

        % Mutate one or both green times
        if rand < mutationRate
            gene = randi(2);
            child1(gene) = child1(gene) + randi([-10 10]);
        end
        if rand < mutationRate
            gene = randi(2);
            child2(gene) = child2(gene) + randi([-10 10]);
        end

        child1 = repairGreenTimes(child1,lowerBound,upperBound);
        child2 = repairGreenTimes(child2,lowerBound,upperBound);

        newPopulation(nextIndex,:) = child1;
        nextIndex = nextIndex + 1;

        if nextIndex <= populationSize
            newPopulation(nextIndex,:) = child2;
            nextIndex = nextIndex + 1;
        end
    end

    population = newPopulation;

    % Evaluate the new generation
    for p = 1:populationSize
        fitness(p) = trafficFitness(population(p,:),arrivalRatePerSecond, ...
            dischargeRatePerSecond,initialQueue,maxQueue,yellowTime, ...
            allRedTime,simulationTime,timeStep);
    end

    if mod(generation,10)==0 || generation==1
        fprintf('Generation %3d of %3d | Best fitness = %.5f\n', ...
            generation,bestFitnessHistory(generation),numberOfGenerations);
    end
end

% Sort once more to identify the best solution in the final population
[fitness,order] = sort(fitness,'ascend');
population = population(order,:);
bestGreen = population(1,:);
bestFitness = fitness(1);
optimizedCycle = sum(bestGreen) + 2*(yellowTime+allRedTime);

fprintf('\nGENETIC ALGORITHM RESULT\n');
fprintf('Optimized North-South green: %.0f seconds\n',bestGreen(1));
fprintf('Optimized East-West green: %.0f seconds\n',bestGreen(2));
fprintf('Optimized cycle length: %.0f seconds\n',optimizedCycle);
fprintf('Best fitness value: %.5f\n',bestFitness);

%% 5. SIMULATE BASELINE AND OPTIMIZED SIGNAL TIMINGS
baselineResult = simulateIntersection(baselineGreen,arrivalRatePerSecond, ...
    dischargeRatePerSecond,initialQueue,maxQueue,yellowTime,allRedTime, ...
    simulationTime,timeStep);

optimizedResult = simulateIntersection(bestGreen,arrivalRatePerSecond, ...
    dischargeRatePerSecond,initialQueue,maxQueue,yellowTime,allRedTime, ...
    simulationTime,timeStep);

%% 6. DISPLAY BASELINE-VERSUS-OPTIMIZED COMPARISON
fprintf('\nBASELINE VS GA-OPTIMIZED RESULTS\n');
fprintf('%-18s %15s %15s\n','Measure','Baseline','GA optimized');
fprintf('%-18s %15.2f %15.2f\n','NS green (sec)',baselineGreen(1),bestGreen(1));
fprintf('%-18s %15.2f %15.2f\n','EW green (sec)',baselineGreen(2),bestGreen(2));
fprintf('%-18s %15.2f %15.2f\n','Cycle (sec)',baselineCycle,optimizedCycle);
fprintf('%-18s %15.2f %15.2f\n','Mean delay* (sec)', ...
    baselineResult.meanDelay,optimizedResult.meanDelay);
fprintf('%-18s %15.2f %15.2f\n','Average total Q', ...
    baselineResult.averageTotalQueue,optimizedResult.averageTotalQueue);
fprintf('%-18s %15.2f %15.2f\n','Final total Q', ...
    sum(baselineResult.finalQueue),sum(optimizedResult.finalQueue));
fprintf('%-18s %15.2f %15.2f\n','Vehicles discharged', ...
    baselineResult.totalDepartures,optimizedResult.totalDepartures);
fprintf('*Mean delay is a queue-area estimate, not individual vehicle tracking.\n');

if baselineResult.meanDelay > 0
    delayReductionPercent = 100*(baselineResult.meanDelay- ...
        optimizedResult.meanDelay)/baselineResult.meanDelay;
else
    delayReductionPercent = NaN;
end
fprintf('Change in mean-delay estimate: %.2f%% (positive means reduction)\n', ...
    delayReductionPercent);

%% 7. PLOT QUEUE LENGTHS FOR EACH APPROACH
timeVector = (1:round(simulationTime/timeStep))'*timeStep;

figure('Name','Queue Length by Approach','Color','w');
for i = 1:4
    subplot(2,2,i);
    plot(timeVector,baselineResult.queueHistory(:,i),'LineWidth',1.2);
    hold on;
    plot(timeVector,optimizedResult.queueHistory(:,i),'--','LineWidth',1.2);
    plot([timeVector(1) timeVector(end)],[maxQueue(i) maxQueue(i)],':');
    xlabel('Time (seconds)');
    ylabel('Queue (vehicles)');
    title(directions{i});
    legend('Baseline','GA optimized','Storage limit','Location','best');
    grid on;
end

%% 8. PLOT TOTAL QUEUE
figure('Name','Total Queue Comparison','Color','w');
plot(timeVector,sum(baselineResult.queueHistory,2),'LineWidth',1.4);
hold on;
plot(timeVector,sum(optimizedResult.queueHistory,2),'--','LineWidth',1.4);
xlabel('Time (seconds)');
ylabel('Total queued vehicles');
title('Total Intersection Queue: Baseline vs GA');
legend('Baseline','GA optimized','Location','best');
grid on;

%% 9. PLOT PERFORMANCE METRICS
figure('Name','Performance Comparison','Color','w');

subplot(1,2,1);
bar([baselineResult.meanDelay optimizedResult.meanDelay]);
set(gca,'XTick',1:2,'XTickLabel',{'Baseline','GA optimized'});
ylabel('Seconds per vehicle (queue-area estimate)');
title('Mean Queueing Delay Estimate');
grid on;

subplot(1,2,2);
bar([sum(baselineResult.finalQueue) sum(optimizedResult.finalQueue)]);
set(gca,'XTick',1:2,'XTickLabel',{'Baseline','GA optimized'});
ylabel('Vehicles');
title('Vehicles Remaining in Queue');
grid on;

%% 10. PLOT GA CONVERGENCE
figure('Name','GA Convergence','Color','w');
plot(1:numberOfGenerations,bestFitnessHistory,'LineWidth',1.4);
xlabel('Generation');
ylabel('Best fitness');
title('Genetic Algorithm Convergence');
grid on;

%% 11. OPTIONAL VALIDATION WITH OBSERVED QUEUE DATA
% If measured data are available, load a numeric matrix with one row per
% simulation time step and four columns ordered North, South, East, West.
% Example: observedQueue = csvread('observed_queues.csv');
% Keep observedQueue = [] when no measured data are available.
observedQueue = [];

if ~isempty(observedQueue)
    if ~isequal(size(observedQueue),size(optimizedResult.queueHistory))
        warning('Observed queue matrix must match the simulated matrix size.');
    else
        validationRMSE = sqrt(mean((observedQueue(:)- ...
            optimizedResult.queueHistory(:)).^2));
        fprintf('Queue validation RMSE: %.4f vehicles\n',validationRMSE);
    end
else
    fprintf('\nNo observed field data supplied; calibration/validation RMSE was not calculated.\n');
end

fprintf('\nSimulation completed successfully if all figures and results appeared.\n');

%% LOCAL FUNCTION 1: REPAIR GREEN TIMES AND CYCLE CONSTRAINT
function x = repairGreenTimes(x,lowerBound,upperBound)
    x = round(x);
    x = max(lowerBound,min(upperBound,x));

    % Required: 52 <= G_NS + G_EW <= 112
    totalGreen = sum(x);
    if totalGreen < 52
        deficit = 52-totalGreen;
        while deficit > 0
            available = find(x < upperBound);
            if isempty(available)
                break;
            end
            j = available(randi(numel(available)));
            x(j) = x(j)+1;
            deficit = deficit-1;
        end
    elseif totalGreen > 112
        excess = totalGreen-112;
        while excess > 0
            available = find(x > lowerBound);
            if isempty(available)
                break;
            end
            j = available(randi(numel(available)));
            x(j) = x(j)-1;
            excess = excess-1;
        end
    end
end

%% LOCAL FUNCTION 2: TOURNAMENT SELECTION
function parent = tournamentSelect(population,fitness)
    n = size(population,1);
    a = randi(n);
    b = randi(n);
    while b==a
        b = randi(n);
    end
    if fitness(a) <= fitness(b)
        parent = population(a,:);
    else
        parent = population(b,:);
    end
end

%% LOCAL FUNCTION 3: FITNESS FUNCTION
function score = trafficFitness(x,arrivalRate,dischargeRate, ...
    initialQueue,maxQueue,yellowTime,allRedTime,simulationTime,timeStep)

    result = simulateIntersection(x,arrivalRate,dischargeRate, ...
        initialQueue,maxQueue,yellowTime,allRedTime,simulationTime,timeStep);

    finalQueueWeight = 10;
    overflowWeight = 1000;

    score = result.meanDelay + finalQueueWeight*sum(result.finalQueue) ...
        + overflowWeight*result.overflowArea;
end

%% LOCAL FUNCTION 4: FOUR-APPROACH TRAFFIC SIMULATION
function result = simulateIntersection(greenTimes,arrivalRate, ...
    dischargeRate,initialQueue,maxQueue,yellowTime,allRedTime, ...
    simulationTime,timeStep)

    greenNS = round(greenTimes(1));
    greenEW = round(greenTimes(2));

    phase1End = greenNS;
    phase2Start = greenNS+yellowTime+allRedTime;
    phase2End = phase2Start+greenEW;

    cycleLength = greenNS+greenEW+2*(yellowTime+allRedTime);
    numberOfSteps = round(simulationTime/timeStep);

    queue = initialQueue;
    queueHistory = zeros(numberOfSteps,4);

    totalQueueArea = 0;
    overflowArea = 0;
    totalDepartures = 0;
    totalArrivals = 0;

    for k = 1:numberOfSteps
        cycleTime = mod((k-1)*timeStep,cycleLength);

        arrivals = arrivalRate*timeStep;
        queueBeforeDeparture = queue+arrivals;
        totalArrivals = totalArrivals+sum(arrivals);

        departures = zeros(1,4);

        if cycleTime < phase1End
            activeApproaches = [1 2];
        elseif cycleTime < phase2Start
            activeApproaches = [];
        elseif cycleTime < phase2End
            activeApproaches = [3 4];
        else
            activeApproaches = [];
        end

        if ~isempty(activeApproaches)
            possibleDischarge = dischargeRate(activeApproaches)*timeStep;
            departures(activeApproaches) = min( ...
                queueBeforeDeparture(activeApproaches),possibleDischarge);
        end

        % Queue conservation: next queue = old queue + arrivals - departures
        queue = max(0,queueBeforeDeparture-departures);
        queueHistory(k,:) = queue;

        totalQueueArea = totalQueueArea+sum(queue)*timeStep;
        overflow = max(0,queue-maxQueue);
        overflowArea = overflowArea+sum(overflow)*timeStep;
        totalDepartures = totalDepartures+sum(departures);
    end

    totalVehiclesConsidered = sum(initialQueue)+totalArrivals;
    meanDelay = totalQueueArea/max(totalVehiclesConsidered,eps);

    result.queueHistory = queueHistory;
    result.finalQueue = queue;
    result.totalQueueArea = totalQueueArea;
    result.averageTotalQueue = totalQueueArea/simulationTime;
    result.meanDelay = meanDelay;
    result.overflowArea = overflowArea;
    result.totalArrivals = totalArrivals;
    result.totalDepartures = totalDepartures;
end
