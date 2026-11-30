function [P, cal, obs] = member1_system_model(obs)
%MEMBER1_SYSTEM_MODEL  Model definition, data preparation, calibration, validation.
%   MEMBER 1 - Capstone Project 4: Smart Traffic Light Control
%
%   KEY COMPONENTS COVERED
%     1. System Model Definition  : arrival rates, vehicle speeds, queues,
%                                   signal timings (green / yellow / all-red)
%     5. Calibration & Validation : fits the demand correction factor to
%                                   observed data on ONE signal plan, then
%                                   validates on a DIFFERENT plan.
%
%   USAGE
%     P            = member1_system_model();      % parameters only
%     [P,cal,obs]  = member1_system_model(true);  % + calibration with
%                                                 %   SYNTHETIC field data
%     [P,cal]      = member1_system_model(obs);   % + calibration with REAL data
%        obs fields: planCal, planVal ([gNS gEW] in s),
%                    calWait, valWait [s/veh], calQ, valQ [mean veh in queue]
%
%   Approach order used by ALL four project files: 1=North 2=South 3=East 4=West
%   Phase 1 serves North+South, Phase 2 serves East+West.
%
%   NOTE: this file defines the ONE shared model - members 2, 3 and 4 all
%   receive the parameter struct P produced here.

if nargin < 1, obs = []; end

%% ---- 1. TRAFFIC DATA (shared by the whole group) ----------------------
P.names       = {'North','South','East','West'};
P.phaseOf     = [1; 1; 2; 2];
P.arrivalPerMin = [12; 10; 15; 13];          % mean arrivals [veh/min]
P.lambda0     = P.arrivalPerMin/60;          % [veh/s]
P.amp         = 0.20;                        % +/-20 % demand wave (0 = constant)
P.period      = 1800;                        % period of the demand wave [s]
P.demandScale = 1.0;                         % correction factor (calibrated below)
P.surgeWindow = [0 0];                       % optional demand surge [t_start t_end] s
P.surgeFactor = ones(4,1);                   % demand multiplier per approach in the surge

P.speedKmh    = [40; 38; 35; 37];            % approach speeds [km/h]
P.lanes       = [2; 2; 2; 2];
P.satFlowLane = 1800;                        % [veh/h/lane]
P.cap         = P.lanes*P.satFlowLane/3600;  % discharge capacity [veh/s] per approach

P.q0          = [8; 6; 12; 10];              % initial queues [veh]
P.qMax        = 30*ones(4,1);                % storage limit per approach [veh]

%% ---- 2. SIGNAL SETTINGS -----------------------------------------------
P.yellow  = 3;   P.allRed = 1;               % per phase [s]
P.gmin    = 15;  P.gmax   = 60;              % green limits [s]
P.cycleMin = 60; P.cycleMax = 120;           % cycle limits [s]
P.g_base  = [35 25];                         % existing fixed plan [gNS gEW]
P.T       = 1800;  P.dt = 1;                 % 30-min horizon, 1-s RK4 step

%% ---- 3. USE OF VEHICLE SPEEDS: clearance-interval safety check --------
% Time to clear the box: (intersection width + vehicle length)/speed.
P.crossWidth = 12;  P.vehLen = 6;            % [m]
P.clearReq   = (P.crossWidth + P.vehLen) ./ (P.speedKmh/3.6);   % [s]
P.clearOK    = (P.yellow + P.allRed) >= max(P.clearReq);
if ~P.clearOK
    warning('Yellow + all-red (%.1f s) is shorter than the %.1f s needed to clear the intersection.', ...
            P.yellow+P.allRed, max(P.clearReq));
end

%% ---- 4. CALIBRATION AND VALIDATION ------------------------------------
cal = [];
if islogical(obs)
    if obs, obs = makeSyntheticObs(P); else, obs = []; end
end
if ~isempty(obs)
    k = fminbnd(@(k) calibrationCost(k,P,obs), 0.5, 1.5);   % 1-D bounded fit
    P.demandScale = k;
    simCal = member2_system_dynamics(P,'fixed',obs.planCal);
    simVal = member2_system_dynamics(P,'fixed',obs.planVal);
    cal.k            = k;
    cal.planCal      = obs.planCal;     cal.planVal = obs.planVal;
    cal.simCalWait   = simCal.avgWait;  cal.obsCalWait = obs.calWait;
    cal.simValWait   = simVal.avgWait;  cal.obsValWait = obs.valWait;
    cal.simValQ      = simVal.meanQueue; cal.obsValQ   = obs.valQ;
    cal.errCalWait   = 100*(simCal.avgWait-obs.calWait)/obs.calWait;   % [%]
    cal.errValWait   = 100*(simVal.avgWait-obs.valWait)/obs.valWait;   % [%]
    cal.errValQ      = 100*(simVal.meanQueue-obs.valQ)/obs.valQ;       % [%]
    cal.rmseWait     = sqrt(mean([simCal.avgWait-obs.calWait, simVal.avgWait-obs.valWait].^2));
    cal.valid        = abs(cal.errValWait) < 10 && abs(cal.errValQ) < 10;
    cal.synthetic    = isfield(obs,'synthetic') && obs.synthetic;
end
end

%% ======================================================================
function c = calibrationCost(k, P, obs)
% Squared relative error of average wait and mean queue on the CALIBRATION plan.
P.demandScale = k;
o = member2_system_dynamics(P,'fixed',obs.planCal);
c = ((o.avgWait-obs.calWait)/obs.calWait)^2 + ((o.meanQueue-obs.calQ)/obs.calQ)^2;
end

function obs = makeSyntheticObs(P)
% SYNTHETIC "field data": no real measurements were available, so they are
% generated from the model with a hidden true demand factor plus 1.5 % noise.
% >>> Replace with real measurements (see header) when you have them. <<<
st = rng;  rng(11);                          % keep results reproducible
Pt = P;  Pt.demandScale = 1.12;
obs.planCal = [35 25];  obs.planVal = [20 40];
a = member2_system_dynamics(Pt,'fixed',obs.planCal);
b = member2_system_dynamics(Pt,'fixed',obs.planVal);
nz = @() 1 + 0.015*randn;
obs.calWait = a.avgWait*nz();  obs.calQ = a.meanQueue*nz();
obs.valWait = b.avgWait*nz();  obs.valQ = b.meanQueue*nz();
obs.synthetic = true;
rng(st);
end


