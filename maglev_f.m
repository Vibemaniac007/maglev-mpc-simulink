function xk1 = maglev_f(xk, uk, Mb, Km, g, tau_i, Ts)
% Discrete-time maglev model (Euler).
% States: x = [xb; v; i], Input u = ic_target (A).
    xb = xk(1);  v = xk(2);  i = xk(3);
    ic = uk(1);

    xb_safe = max(xb, 5e-4);                 % guard small xb (0.5 mm)
    vdot = -g - (Km * i^2) / (2 * Mb * xb_safe^2);
    idot = (ic - i) / tau_i;

    xk1 = [ xb + Ts*v ;
            v  + Ts*vdot ;
            i  + Ts*idot ];
end
