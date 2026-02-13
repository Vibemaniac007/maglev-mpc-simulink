function xk1 = ekf_maglev_f(xk, uk)
% Wrapper for EKF block: reads params from base workspace.
    Mb   = evalin('base','Mb');
    Km   = evalin('base','Km');
    g    = evalin('base','g');
    Ti   = evalin('base','Ti');
    Ts   = evalin('base','Ts');
    tau_i = Ti;                  % inner current loop time constant

    xk1 = maglev_f(xk, uk, Mb, Km, g, tau_i, Ts);
end
