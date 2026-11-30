function [best, bestFit, hist, costFcn] = member3_ga_optimization(P, opts)
%MEMBER3_GA_OPTIMIZATION  Genetic Algorithm for optimal green durations.
%   MEMBER 3 - Capstone Project 4: Smart Traffic Light Control
%
%   KEY COMPONENT 4 - Optimization Integration
%     Decision variables : x = [gNS gEW]  integer green times [s]
%     Objective          : minimise average waiting time returned by
%                          member2_system_dynamics (same model for everyone)
%                          + a penalty on queue-storage overflow
%     Constraints        : gmin <= g <= gmax and cycleMin <= cycle <= cycleMax,
%                          enforced by a repair operator (every individual is
%                          always feasible)
%     Operators          : tournament selection, arithmetic crossover,
%                          integer mutation, elitism, fitness cache
%     No toolbox required.
%
%   [best,bestFit,hist,costFcn] = member3_ga_optimization(P)
%   [...] = member3_ga_optimization(P, opts)   opts: pop, gens, pc, pm, step, elite, tourn
%   costFcn is returned so Member 4 can check the GA against a grid search.

if nargin < 2, opts = struct(); end
d.pop = 40; d.gens = 50; d.pc = 0.85; d.pm = 0.25; d.step = 8; d.elite = 2; d.tourn = 3;
fn = fieldnames(d);
for i = 1:numel(fn)
    if ~isfield(opts,fn{i}), opts.(fn{i}) = d.(fn{i}); end
end

Lost = P.yellow + P.allRed;
lb = [P.gmin P.gmin];  ub = [P.gmax P.gmax];
gLo = P.cycleMin - 2*Lost;  gHi = P.cycleMax - 2*Lost;   % allowed total green
cache = containers.Map('KeyType','char','ValueType','double');
costFcn = @(x) evaluate(P, x);

n = opts.pop;
pop = zeros(n,2);
for i = 1:n
    pop(i,:) = repair(round(lb + rand(1,2).*(ub-lb)), lb, ub, gLo, gHi);
end
pop(1,:) = P.g_base;                             % seed with the existing plan
hist.best = zeros(opts.gens,1);  hist.mean = hist.best;  hist.x = zeros(opts.gens,2);
bestFit = inf;  best = pop(1,:);

for gen = 1:opts.gens
    fit = zeros(n,1);
    for i = 1:n, fit(i) = cachedCost(pop(i,:)); end        % evaluation
    [fit, idx] = sort(fit);  pop = pop(idx,:);
    if fit(1) < bestFit, bestFit = fit(1); best = pop(1,:); end
    hist.best(gen) = bestFit;  hist.mean(gen) = mean(fit);  hist.x(gen,:) = best;

    newPop = pop(1:opts.elite,:);                           % elitism
    while size(newPop,1) < n
        p1 = tournament(pop, fit, opts.tourn);              % selection
        p2 = tournament(pop, fit, opts.tourn);
        c  = p1;
        if rand < opts.pc                                   % crossover
            a = rand;  c = a*p1 + (1-a)*p2;
        end
        for j = 1:2                                         % mutation
            if rand < opts.pm, c(j) = c(j) + randi([-opts.step opts.step]); end
        end
        newPop(end+1,:) = repair(round(c), lb, ub, gLo, gHi); %#ok<AGROW>
    end
    pop = newPop;
end

    function c = cachedCost(x)                              % nested: uses cache
        key = sprintf('%d_%d', x(1), x(2));
        if isKey(cache,key), c = cache(key); else, c = evaluate(P,x); cache(key) = c; end
    end
end

%% ======================================================================
function c = evaluate(P, x)
% Fitness: average waiting time [s/veh] + overflow penalty.
o = member2_system_dynamics(P, 'fixed', x);
c = o.avgWait + 0.1*o.overflow;
end

function x = repair(x, lb, ub, gLo, gHi)
% Integer bounds + total-green (i.e. cycle length) constraint.
x = min(max(round(x), lb), ub);
for it = 1:200
    tot = sum(x);
    if tot < gLo
        [~,j] = min(x);  x(j) = min(x(j)+1, ub(j));        % grow the shorter green
        if all(x >= ub), break; end
    elseif tot > gHi
        [~,j] = max(x);  x(j) = max(x(j)-1, lb(j));        % shrink the longer green
        if all(x <= lb), break; end
    else
        break;
    end
end
end

function w = tournament(pop, fit, k)
idx = randi(size(pop,1), k, 1);
[~,j] = min(fit(idx));
w = pop(idx(j),:);
end
