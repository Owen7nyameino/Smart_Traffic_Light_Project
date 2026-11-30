function out = member2_system_dynamics(P, strategy, g, T)
%MEMBER2_SYSTEM_DYNAMICS  System-dynamics model, control strategy and simulation.
%   MEMBER 2 - Capstone Project 4: Smart Traffic Light Control
%
%   KEY COMPONENTS COVERED
%     2. System Dynamics Equations (differential equations, RK4 solver)
%     3. Traffic Light Control Strategy (fixed, adaptive)
%     6. Simulation loop (baseline vs optimised scenarios are run by Member 4)
%
%   STATE per approach i:   q_i queue [veh],  W_i cumulative waiting [veh*s],
%                           A_i cumulative arrivals [veh]
%   DIFFERENTIAL EQUATIONS
%       dq_i/dt = lambda_i(t) - u_i(t) * min( cap_i , q_i/dt )
%       dW_i/dt = q_i
%       dA_i/dt = lambda_i(t)
%       lambda_i(t) = demandScale*lambda0_i*(1 + amp*sin(2*pi*t/period))
%   u_i(t)=1 only while the phase serving approach i is GREEN (0 during red,
%   yellow and all-red). cap_i = lanes*saturation flow = vehicle capacity.
%   Little's law gives the average waiting time:  avgWait = W_total / vehicles.
%
%   CONTROL STRATEGIES   (g = [gNS gEW] green durations [s])
%     'fixed'    : same greens every cycle.
%     'adaptive' : g1+g2 is a green budget re-split at the start of every cycle
%                  using the queue lengths measured (sensor data) over the
%                  PREVIOUS cycle, smoothed with the previous split
%                  (share = 0.7*old + 0.3*measured) so it does not oscillate.
%
%   OUTPUT fields: t, Q, runWait, signal, arrHist, depHist, avgWait,
%     avgWaitApproach, meanQueue, meanQueueApproach, maxQueue, finalQueue,
%     throughput, overflow, cycle, greenLog.

if nargin < 4 || isempty(T), T = P.T; end
dt = P.dt;  N = round(T/dt);
Lost = P.yellow + P.allRed;
Y = zeros(N+1,12);  Y(1,1:4) = P.q0(:)';
t = (0:N)'*dt;
arrHist = zeros(N,4);  depHist = zeros(N,4);  sig = zeros(N,2);
tc = 0;  newCycle = true;  greenLog = zeros(0,2);
s1 = 0; s2 = 0; s3 = 0; C = 1;
share = g(1)/sum(g);  accQ = [0 0];  cnt = 0;   % adaptive-control memory

for k = 1:N
    if newCycle                                  % --- control strategy
        [gc, share] = controlStrategy(P, strategy, g, accQ, cnt, share);
        accQ = [0 0];  cnt = 0;
        greenLog(end+1,:) = gc;                  %#ok<AGROW>
        s1 = gc(1);  s2 = s1 + Lost;
        s3 = s2 + gc(2);  C = s3 + Lost;
        newCycle = false;
    end
    if tc < s1
        act = [1;1;0;0];  sig(k,1) = 1;          % N-S green
    elseif tc >= s2 && tc < s3
        act = [0;0;1;1];  sig(k,2) = 1;          % E-W green
    else
        act = [0;0;0;0];                         % yellow / all-red
    end
    y = Y(k,:)';  tk = t(k);
    [lam,srv] = rates(P, tk, y(1:4), act, dt);
    arrHist(k,:) = lam';  depHist(k,:) = srv';
    k1 = deriv(P, tk,      y,          act, dt);   % --- RK4 integration
    k2 = deriv(P, tk+dt/2, y+dt/2*k1,  act, dt);
    k3 = deriv(P, tk+dt/2, y+dt/2*k2,  act, dt);
    k4 = deriv(P, tk+dt,   y+dt*k3,    act, dt);
    yn = y + dt/6*(k1+2*k2+2*k3+k4);
    yn(1:4) = max(yn(1:4),0);
    Y(k+1,:) = yn';
    accQ = accQ + [sum(yn(1:2)) sum(yn(3:4))];  cnt = cnt + 1;   % queue sensors
    tc = tc + dt;
    if tc >= C - 1e-9, tc = tc - C; newCycle = true; end
end

%% ---- performance metrics
vehicles = sum(Y(end,9:12)) + sum(P.q0);         % arrivals + initial queue
out.t = t;  out.Q = Y(:,1:4);  out.signal = sig;
out.arrHist = arrHist;  out.depHist = depHist;
out.runWait = sum(Y(:,5:8),2) ./ max(sum(Y(:,9:12),2)+sum(P.q0), eps);
out.avgWait = sum(Y(end,5:8)) / vehicles;                      % [s/veh]
out.avgWaitApproach = Y(end,5:8) ./ (Y(end,9:12) + P.q0');
out.meanQueue = mean(sum(Y(:,1:4),2));
out.meanQueueApproach = mean(Y(:,1:4),1);
out.maxQueue  = max(max(Y(:,1:4)));
out.finalQueue = Y(end,1:4);
out.throughput = vehicles - sum(Y(end,1:4));
out.overflow  = sum(sum(max(Y(1:end-1,1:4) - P.qMax', 0)))*dt;  % veh*s above storage
out.cycle     = mean(sum(greenLog,2)) + 2*Lost;
out.greenLog  = greenLog;
end

%% ======================================================================
function [lam, srv] = rates(P, t, q, act, dt)
% Arrival rate and discharge rate at time t.
lam = P.demandScale * P.lambda0 .* (1 + P.amp*sin(2*pi*t/P.period));
if t >= P.surgeWindow(1) && t < P.surgeWindow(2), lam = lam .* P.surgeFactor; end  % optional demand surge
srv = act .* min(P.cap, max(q,0)/dt);            % cannot serve more than exists
end

function dy = deriv(P, t, y, act, dt)
% Right-hand side of the system of differential equations.
q = max(y(1:4),0);
[lam,srv] = rates(P, t, q, act, dt);
dy = [lam - srv;  q;  lam];                      % dq/dt ; dW/dt ; dA/dt
end

function [gc, share] = controlStrategy(P, strategy, g, accQ, cnt, share)
% Green durations [gNS gEW] for the coming cycle.
switch lower(strategy)
    case 'fixed'
        gc = g(:)';
    case 'adaptive'
        G = sum(g);
        if cnt > 0
            a = accQ/cnt;                            % mean queue per phase, last cycle
            measured = (a(1)+1)/(a(1)+a(2)+2);       % +1 avoids 0/0 on empty queues
            share = 0.7*share + 0.3*measured;        % smoothed split
        end
        g1 = min(max(G*share, P.gmin), G-P.gmin);
        gc = [g1, G-g1];
    otherwise
        error('Unknown control strategy "%s".', strategy);
end
end
