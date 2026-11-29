%% PROJECT 4: SMART TRAFFIC LIGHT CONTROL
%% MEMBER 3: TRAFFIC LIGHT OPTIMIZATION USING CUSTOM GA

clc;
clear;
close all;

rng(42);

%% 1. TRAFFIC PARAMETERS

arrivalRates   = [12; 10; 9; 11];
vehicleSpeeds  = [40; 40; 35; 35];
queueCapacity  = [50; 50; 50; 50];
initialQueues  = [10; 8; 12; 7];
serviceRate    = [0.5; 0.5; 0.45; 0.45];

simulationTime = 1800;
dt             = 1;
yellowTime     = 3;

initialGreen = [30; 30];

%% 2. BASELINE FIXED-TIMING SIMULATION

[baselineMetrics, ~] = simulateTraffic( ...
    initialGreen, arrivalRates, serviceRate, ...
    initialQueues, queueCapacity, ...
    simulationTime, dt, yellowTime);

baselineCycle = sum(initialGreen) + 2*yellowTime;

%% 3. GENETIC ALGORITHM SETTINGS

populationSize = 40;
maxGenerations = 60;

numberOfVariables = 2;

lowerBounds = [10 10];
upperBounds = [60 60];

crossoverRate = 0.8;
mutationRate = 0.1;

%% 4. INITIALIZE POPULATION

population = zeros(populationSize, numberOfVariables);

for i = 1:populationSize

    population(i,:) = lowerBounds + ...
        rand(1,numberOfVariables).*(upperBounds-lowerBounds);

end

bestFitnessHistory = zeros(maxGenerations,1);

globalBestFitness = inf;
globalBestIndividual = initialGreen';

%% 5. RUN CUSTOM GENETIC ALGORITHM

fprintf('Starting Genetic Algorithm Optimization...\n');

for generation = 1:maxGenerations

    fitness = zeros(populationSize,1);

    % Evaluate population
    for i = 1:populationSize

        fitness(i) = gaFitnessWrapper( ...
            population(i,:), arrivalRates, ...
            serviceRate, initialQueues, ...
            queueCapacity, simulationTime, dt, yellowTime);

    end

    % Find best individual
    [generationBest,index] = min(fitness);

    generationBestIndividual = population(index,:);

    % Update global best
    if generationBest < globalBestFitness

        globalBestFitness = generationBest;
        globalBestIndividual = generationBestIndividual;

    end

    bestFitnessHistory(generation) = globalBestFitness;

    fprintf('Generation %d | Best Waiting Time: %.4f\n', ...
        generation, globalBestFitness);

    %% CREATE NEW POPULATION

    newPopulation = zeros(size(population));

    % Elitism: preserve the best solution
    newPopulation(1,:) = generationBestIndividual;

    for i = 2:2:populationSize

        % Tournament selection
        parent1 = tournamentSelection(population,fitness);
        parent2 = tournamentSelection(population,fitness);

        % Crossover
        child1 = parent1;
        child2 = parent2;

        if rand < crossoverRate

            alpha = rand;

            child1 = alpha*parent1 + (1-alpha)*parent2;

            child2 = alpha*parent2 + (1-alpha)*parent1;

        end

        % Mutation
        for j = 1:numberOfVariables

            if rand < mutationRate
                child1(j) = child1(j) + randn*5;
            end

            if rand < mutationRate
                child2(j) = child2(j) + randn*5;
            end

        end

        % Apply green-time boundaries
        child1 = max(lowerBounds,min(upperBounds,child1));
        child2 = max(lowerBounds,min(upperBounds,child2));

        % Apply cycle-length constraint
        child1 = repairSolution(child1);
        child2 = repairSolution(child2);

        newPopulation(i,:) = child1;

        if i+1 <= populationSize
            newPopulation(i+1,:) = child2;
        end

    end

    population = newPopulation;

end

%% 6. EVALUATE OPTIMIZED TRAFFIC LIGHT TIMINGS

optimalGreen = round(globalBestIndividual(:));

[optimizedMetrics, optimizedResults] = simulateTraffic( ...
    optimalGreen, arrivalRates, serviceRate, ...
    initialQueues, queueCapacity, ...
    simulationTime, dt, yellowTime);

optimalCycle = sum(optimalGreen) + 2*yellowTime;

waitReductionPct = ...
    ((baselineMetrics.averageWaitingTime - ...
    optimizedMetrics.averageWaitingTime) / ...
    max(baselineMetrics.averageWaitingTime,eps))*100;

%% 7. DISPLAY RESULTS

fprintf('\n===============================================\n');
fprintf(' MEMBER 3: TRAFFIC OPTIMIZATION RESULTS\n');
fprintf('===============================================\n');

fprintf('Original North-South Green: %.2f seconds\n',initialGreen(1));
fprintf('Original East-West Green: %.2f seconds\n',initialGreen(2));

fprintf('\nOptimized North-South Green: %.2f seconds\n',optimalGreen(1));
fprintf('Optimized East-West Green: %.2f seconds\n',optimalGreen(2));

fprintf('\nOriginal Average Waiting Time: %.4f seconds\n', ...
    baselineMetrics.averageWaitingTime);

fprintf('Optimized Average Waiting Time: %.4f seconds\n', ...
    optimizedMetrics.averageWaitingTime);

fprintf('\nWaiting Time Reduction: %.2f%%\n',waitReductionPct);

fprintf('===============================================\n');

%% 8. COMPARISON TABLE

ComparisonTable = table( ...
    [initialGreen(1); initialGreen(2); baselineCycle; ...
    baselineMetrics.averageWaitingTime; ...
    baselineMetrics.totalDepartures; ...
    sum(baselineMetrics.finalQueues)], ...
    [optimalGreen(1); optimalGreen(2); optimalCycle; ...
    optimizedMetrics.averageWaitingTime; ...
    optimizedMetrics.totalDepartures; ...
    sum(optimizedMetrics.finalQueues)], ...
    'VariableNames',{'Fixed_Baseline','GA_Optimized'}, ...
    'RowNames',{ ...
    'North-South Green (s)', ...
    'East-West Green (s)', ...
    'Total Cycle Length (s)', ...
    'Average Waiting Time (s)', ...
    'Total Vehicles Departed', ...
    'Remaining Queue at End'});

disp(ComparisonTable);

%% 9. GA CONVERGENCE GRAPH

figure;

plot(1:maxGenerations,bestFitnessHistory,'LineWidth',2);

xlabel('Generation');
ylabel('Best Average Waiting Time');

title('Genetic Algorithm Optimization Progress');

grid on;

%% 10. WAITING TIME COMPARISON GRAPH

figure;

bar([baselineMetrics.averageWaitingTime, ...
    optimizedMetrics.averageWaitingTime]);

set(gca,'XTickLabel',{'Fixed Timing','Optimized Timing'});

ylabel('Average Waiting Time (seconds)');

title('Fixed vs Optimized Traffic Light Timings');

grid on;

%% 11. FITNESS FUNCTION

function avgWait = gaFitnessWrapper( ...
    x, arrivalRates, serviceRate, initialQueues, ...
    queueCapacity, simulationTime, dt, yellowTime)

    greenCandidate = round(x(:));

    % Check cycle length constraints
    if sum(greenCandidate) < 54 || sum(greenCandidate) > 114

        avgWait = 1e6;
        return;

    end

    [metrics,~] = simulateTraffic( ...
        greenCandidate, arrivalRates, serviceRate, ...
        initialQueues, queueCapacity, ...
        simulationTime, dt, yellowTime);

    avgWait = metrics.averageWaitingTime;

    % Penalize queues reaching their capacity
    if any(metrics.finalQueues >= queueCapacity)

        avgWait = avgWait + 100;

    end

end

%% 12. TOURNAMENT SELECTION

function parent = tournamentSelection(population,fitness)

    tournamentSize = 3;

    candidates = randperm(size(population,1),tournamentSize);

    [~,index] = min(fitness(candidates));

    parent = population(candidates(index),:);

end

%% 13. REPAIR GREEN-TIME SOLUTIONS

function solution = repairSolution(solution)

    solution = round(solution);

    solution = max([10 10],min([60 60],solution));

    if sum(solution) < 54

        solution(1) = solution(1) + (54-sum(solution));

    elseif sum(solution) > 114

        solution(1) = solution(1) - (sum(solution)-114);

    end

    solution = max([10 10],min([60 60],solution));

end

%% 14. MEMBER 2 TRAFFIC SIMULATION

function [metrics,results] = simulateTraffic( ...
    greenTimes,arrivalRates,serviceRate, ...
    initialQueues,queueCapacity, ...
    simulationTime,dt,yellowTime)

    directions = 4;

    queues = initialQueues;

    arrivalAccumulator = zeros(directions,1);

    totalWaiting = zeros(directions,1);
    totalArrivals = zeros(directions,1);
    totalDepartures = zeros(directions,1);

    queueHistory = zeros(directions,simulationTime);
    arrivalHistory = zeros(directions,simulationTime);
    departureHistory = zeros(directions,simulationTime);

    signalHistory = zeros(2,simulationTime);

    cycleLength = sum(greenTimes) + 2*yellowTime;

    for t = 1:simulationTime

        cyclePosition = mod((t-1)*dt,cycleLength);

        if cyclePosition < greenTimes(1)

            greenNS = true;
            greenEW = false;

        elseif cyclePosition < greenTimes(1)+yellowTime

            greenNS = false;
            greenEW = false;

        elseif cyclePosition < greenTimes(1)+yellowTime+greenTimes(2)

            greenNS = false;
            greenEW = true;

        else

            greenNS = false;
            greenEW = false;

        end

        signalHistory(1,t) = greenNS;
        signalHistory(2,t) = greenEW;

        arrivalAccumulator = arrivalAccumulator + ...
            (arrivalRates/60)*dt;

        arrivals = floor(arrivalAccumulator);

        arrivalAccumulator = arrivalAccumulator-arrivals;

        totalArrivals = totalArrivals+arrivals;

        departures = zeros(directions,1);

        if greenNS

            departures(1) = min( ...
                queues(1)+arrivals(1),serviceRate(1)*dt);

            departures(2) = min( ...
                queues(2)+arrivals(2),serviceRate(2)*dt);

        end

        if greenEW

            departures(3) = min( ...
                queues(3)+arrivals(3),serviceRate(3)*dt);

            departures(4) = min( ...
                queues(4)+arrivals(4),serviceRate(4)*dt);

        end

        queues = queues+arrivals-departures;

        queues = max(queues,0);

        queues = min(queues,queueCapacity);

        totalWaiting = totalWaiting+queues*dt;

        totalDepartures = totalDepartures+departures;

        queueHistory(:,t) = queues;

        arrivalHistory(:,t) = arrivals;

        departureHistory(:,t) = departures;

    end

    waitingTimeByDirection = ...
        totalWaiting./max(totalArrivals,1);

    averageWaitingTime = ...
        sum(totalWaiting)/max(sum(totalArrivals),1);

    metrics.averageWaitingTime = averageWaitingTime;

    metrics.waitingTimeByDirection = waitingTimeByDirection;

    metrics.totalArrivals = sum(totalArrivals);

    metrics.totalDepartures = sum(totalDepartures);

    metrics.finalQueues = queues;

    metrics.totalWaiting = sum(totalWaiting);

    results.queueHistory = queueHistory;

    results.arrivalHistory = arrivalHistory;

    results.departureHistory = departureHistory;

    results.signalHistory = signalHistory;

end