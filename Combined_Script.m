%% Parameters for the PI Controller
K = 130;
Ti = 0.00596;
%% Calculation of the gain factors
Ki_c = K/Ti;
Kp_c = K;
setup_maglev();
%% Parameters for the PID  controller
%V11
 K_m = -214.6;
 Ti_m = 0.128;
 Td_m = 0.0321;

%V12
 K_m = -169.8;
 Ti_m = 0.18;
 Td_m = 0.045;

% Calculation of the gain factors
Ki_b = K_m/Ti_m
Kp_b = K_m
Kd_b = K_m*Td_m

xb0 = 14e-3; 
i0 = sqrt(2*Mb*g/Km)*xb0;
Z1 = (Km*i0^2)/(Mb*xb0^3);
Z2 = (Km*i0)/(Mb*xb0^2);
A = [0 1 0; Z1 0 -Z2; 0 0 -(Rs+Rc)/Lc];
B = [0; 0; 1/Lc];
C = [1 0 0];
D = [0];

lambda = 8;
%Eigenwerte von Beobachter festlegen
ew_pi_beo = [-lambda*sqrt(Z1) -lambda*sqrt(Z1) -lambda*sqrt(Z1)];

%Verstärkung berechnen mit Ackermannformel
k_pi_beo = acker(A',C',ew_pi_beo)';

x0_ges = [0.014; 0; i0]; %xb(0) = 0.014 Ball liegt auf Podest; xbdot(0) = 0 Ball ist in Ruhe, Geschwindigkeit 0
%% Input the PreFilter and Dynamic Feedforward as a Transfer Function with the s variable.
s = tf('s');

%% Pre Filter
V = 1/(1+0.448*s+0.1024*s^2);
%% Linear feedforward control target trajectory parameters
c0 = 142.857;
c2 = -0.10204;

%% Feedforward for step change of reference variable (inlcuding prefilter)
Gv = V*((s^2-1400)/-9.8) ;



EKF_x0 = [xb0; 0; i0]

% Make height hug the measurement; let velocity/current adapt faster
EKF_P0 = diag([1e-6,  2e-1, 5e-2]);     % more initial uncertainty on v,i
EKF_Q  = diag([1e-7,  2e-1, 2e-2]);     % ↑ process noise on v (Q22) mainly
EKF_R  = (1.5e-4)^2;                    % ~0.15 mm std for height

assignin('base','EKF_P0',EKF_P0);
assignin('base','EKF_Q', EKF_Q);
assignin('base','EKF_R', EKF_R);



