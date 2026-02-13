setup_maglev();


%% Parameters for the PID  controller
% Enter the calculated values here

 %V11
 K_m = -214.6;
 Ti_m = 0.128;
 Td_m = 0.0321;

 %V12
 K_m = -169.8;
 Ti_m = 0.18;
 Td_m = 0.045;


%% %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
% Calculation of the gain factors
Ki_b = K_m/Ti_m
Kp_b = K_m
Kd_b = K_m*Td_m

%Beobachter
xb0 = 14e-3;    %selbst gewählt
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
