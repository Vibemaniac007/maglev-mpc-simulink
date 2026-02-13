%% Input the PreFilter and Dynamic Feedforward as a Transfer Function with the s variable.
s = tf('s');

%% Pre Filter
V = 1/(1+0.448*s+0.1024*s^2);
%% Linear feedforward control target trajectory parameters
c0 = 142.857;
c2 = -0.10204;

%% Feedforward for step change of reference variable (inlcuding prefilter)
Gv = V*((s^2-1400)/-9.8) ;

