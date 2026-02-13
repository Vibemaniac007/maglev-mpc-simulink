function xk1 = myStateTransitionFcn(xk, uk)
% EKF/MPC state-transition for maglev (discrete Euler).
% States: x = [xb; v; i], but current has NO dynamics (i_next := ic_cmd).
% Input:  uk(1) = ic_cmd [A].

    % --- constants ---
    Mb   = 0.068;     % kg
    g    = 9.81;      % m/s^2
    Km   = 6.53e-5;   % N*m^2/A^2
    Ts   = 1e-3;      % s (sample time)

    % unpack
    xb = xk(1);                 % [m]
    v  = xk(2);                 % [m/s]
    ic = uk(1);                 % commanded coil current [A]

    % guard against division by zero near the pole face
    xb_safe = max(xb, 5e-4);

    % mechanics with algebraic current (no current dynamics)
    vdot = -g - (Km * ic * ic) / (2 * Mb * xb_safe * xb_safe);

    % forward Euler
    xb_next = xb + Ts * v;
    v_next  = v  + Ts * vdot;

    % current is assumed perfectly tracked by inner loop
    i_next  = ic;

    xk1 = [xb_next; v_next; i_next];
end
