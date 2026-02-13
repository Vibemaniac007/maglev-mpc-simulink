%% ------- Maglev linear model for MPC (around xb0 = 0.013 m) -------
m   = 0.068;             % kg
g   = 9.81;              % m/s^2
Km  = 6.53e-5;           % N*m^2/A^2 (coil "magnetic" constant)
xb0 = 0.013;             % m (hover height you operate around)
Ts  = 1e-3;              % 1 ms sample time

% Equilibrium current (A) and useful constant:
ic0 = sqrt(2*m*g*xb0^2 / Km);        % ≈ 1.858 A
a21 = (Km*ic0^2)/(m*xb0^3);          % ≈ 1509.23  [s^-2]
a23 = -(Km*ic0)/(m*xb0^2);           % ≈ -10.5586 [m*s^-2/A]

tau_c = 5e-3;            % inner current loop time constant ~5 ms (use your measured value if different)

% Continuous-time small-signal model: x=[xb ; xbdot ; ic], u=i_c,target
A = [ 0    1      0;
      a21  0     a23;
      0    0   -1/tau_c ];
B = [0; 0; 1/tau_c];
C = [1 0 0];  D = 0;

% Discretize
sysc = ss(A,B,C,D);
sysd = c2d(sysc, Ts);    % requires Control System Toolbox

% Build MPC
Np = 200;   % prediction horizon (0.2 s)
Nc = 10;    % control horizon
mpcMaglev = mpc(sysd, Ts, Np, Nc);

% Weights (start here; tweak later)
mpcMaglev.Weights.OutputVariables          = 1;    % position
mpcMaglev.Weights.ManipulatedVariables     = 0.01; % absolute current size
mpcMaglev.Weights.ManipulatedVariablesRate = 2;    % penalize fast changes (adds damping)

% Constraints (edit to your hardware)
mpcMaglev.MV.Min = 0.5;     % A  (lower safe current)
mpcMaglev.MV.Max = 3.0;     % A  (upper current limit)

% Current slew limit from V = L di/dt (example with 24 V supply):
L  = 0.4125;                 % H
Vmax = 24;                   % V  <-- change to your amplifier limit
di_dt = Vmax/L;              % A/s
mpcMaglev.MV.RateMin = -di_dt*Ts;   % A per sample
mpcMaglev.MV.RateMax =  di_dt*Ts;

% Output disturbance model: integrator to remove small bias
p = size(sysd.C,1);                  % number of measured outputs
setoutdist(mpcMaglev,'model',tf(eye(p),[1 -1],Ts));

% Tell MPC the nominal operating point (helps first move)
mpcMaglev.Model.Nominal = struct('X',[xb0;0;ic0],'U',ic0,'Y',xb0);
