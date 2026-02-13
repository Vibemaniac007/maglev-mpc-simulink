function setup_maglev_nmpc_ekf
% Nonlinear MPC + EKF setup for MagLev (x=[xb; v; i], MV=ic_target).
% SAFE DEFAULTS:
%   - No params port required
%   - No custom cost required
%   - NO reference preview expected (ref is scalar)
% This avoids the "Index ... must not exceed 40" error.

%% --------- Defaults (only if not already in base workspace) -------------
assignDefault('Mb',  0.068);      % kg
assignDefault('g',   9.81);       % m/s^2
assignDefault('Km',  6.53e-5);    % N*m^2/A^2
assignDefault('xb0', 14e-3);      % m  (target hover: 12 mm)
assignDefault('Ti',  0.00596);    % s  (inner current-loop time constant)
assignDefault('Ts',  1e-3);       % s  (controller/estimator sample time)

Mb   = evalin('base','Mb');
g    = evalin('base','g');
Km   = evalin('base','Km');
xb0  = evalin('base','xb0');
Ti   = evalin('base','Ti');
Ts   = evalin('base','Ts');

% Equilibrium (used for initial states / last_mv IC)
i0    = sqrt(2*Mb*g/Km)*xb0;
x0    = [xb0; 0; i0]; %#ok<NASGU>
u0    = i0;           %#ok<NASGU>

%% --------- Build a fresh nlmpc object (no params, no custom cost) -------
if evalin('base','exist(''nlmpcMaglev'',''var'')'); evalin('base','clear(''nlmpcMaglev'')'); end

nx = 3; ny = 1; nu = 1;
nlmpcMaglev = nlmpc(nx, ny, nu);
nlmpcMaglev.Ts = Ts;

% Horizons (P must match what you feed if you later enable preview)
nlmpcMaglev.PredictionHorizon = 40;   % P
nlmpcMaglev.ControlHorizon    = 10;

% Use base-reading model, NO parameters
nlmpcMaglev.Model.StateFcn           = @maglev_f_base; % (x,u) only
nlmpcMaglev.Model.OutputFcn          = @maglev_h;      % y = xb
nlmpcMaglev.Model.NumberOfParameters = 0;              % <-- no params port

% Constraints and rate limits (per sample at Ts)
nlmpcMaglev.MV.Min     = 0.0;    % A
nlmpcMaglev.MV.Max     = 3.0;    % A
nlmpcMaglev.MV.RateMin = -0.3;   % A/step (≈300 A/s at Ts=1 ms)
nlmpcMaglev.MV.RateMax =  0.3;   % A/step

% (Optional) state bounds + scaling to help optimizer
nlmpcMaglev.States(1).Min = 8e-3;   nlmpcMaglev.States(1).Max = 20e-3;
nlmpcMaglev.States(1).ScaleFactor = 0.01;  % xb ~ 1 cm
nlmpcMaglev.States(2).ScaleFactor = 0.1;   % v  ~ 0.1 m/s
nlmpcMaglev.States(3).ScaleFactor = 1.0;   % i  ~ 1 A
nlmpcMaglev.OV(1).ScaleFactor      = 0.01; % y = xb
nlmpcMaglev.MV(1).ScaleFactor      = 1.0;  % current

% Built-in quadratic objective (NO custom cost required)
nlmpcMaglev.Weights.OutputVariables          = 1;    % Wy
nlmpcMaglev.Weights.ManipulatedVariables     = 1e-3; % Wu
nlmpcMaglev.Weights.ManipulatedVariablesRate = 1e-1; % Wdu
nlmpcMaglev.Optimization.CustomCostFcn       = [];   % <-- clear any custom cost

% Export controller & handy constants
assignin('base','nlmpcMaglev',nlmpcMaglev);
assignin('base','i0', i0);                       % for Unit Delay IC
assignin('base','P',  nlmpcMaglev.PredictionHorizon);
assignin('base','Ts', Ts);

%% --------- EKF helper variables (names used in EKF mask) ----------------
assignin('base','EKF_x0', [xb0; 0; i0]);
assignin('base','EKF_P0', diag([1e-6, 1e-4, 1e-4]));
assignin('base','EKF_Q',  diag([1e-8, 1e-6, 1e-4]));
assignin('base','EKF_R',  (2e-4)^2);  % ~0.2 mm^2

%% --------- (Optional) Preview-ready example variables -------------------
% If later you turn ON "Reference preview" in the NMPC block,
% FEED ref as a P-by-1 vector (exactly P rows). Examples:
P = nlmpcMaglev.PredictionHorizon; %#ok<NASGU>
REF_PREVIEW_Const = xb0*ones(P,1);     % constant 12 mm horizon
assignin('base','REF_PREVIEW_Const', REF_PREVIEW_Const);

% If you need a step at 0.5 s from 12 mm to 15 mm, build it externally
% and ALWAYS keep size = [P,1] at each sample.

fprintf('NLMPC ready (NO params, NO custom cost, NO preview expected).\n');
fprintf('Block inputs should be: x[3x1], ref[scalar], last_mv[scalar].\n');

%% --------- Local functions (used by NLMPC) ------------------------------
function xk1 = maglev_f_base(xk, uk)
% Discrete-time maglev model (Euler), reads constants from base workspace.
% States: x = [xb; v; i], Input u = ic_target (A).
    Mb   = evalin('base','Mb');
    Km   = evalin('base','Km');
    g    = evalin('base','g');
    Ti   = evalin('base','Ti');
    Ts   = evalin('base','Ts');
    tau_i = Ti;

    xb = xk(1);  v = xk(2);  i = xk(3);
    ic = uk(1);

    xb_safe = max(xb, 5e-4);                 % guard 0.5 mm
    vdot = -g - (Km * i^2) / (2 * Mb * xb_safe^2);
    idot = (ic - i) / tau_i;

    xb_next = xb + Ts*v;
    v_next  = v  + Ts*vdot;
    i_next  = i  + Ts*idot;

    % optional physical clamps for robustness
    xb_next = min(max(xb_next, 8e-3), 20e-3);
    v_next  = min(max(v_next,  -1.0),  1.0);
    i_next  = min(max(i_next,   0.0),  3.0);

    xk1 = [ xb_next; v_next; i_next ];
end

function yk = maglev_h(xk, varargin)
% Measurement function: y = xb
    yk = xk(1);
end

function assignDefault(name, value)
    if ~evalin('base', sprintf('exist(''%s'',''var'')', name))
        assignin('base', name, value);
    end
end

end
