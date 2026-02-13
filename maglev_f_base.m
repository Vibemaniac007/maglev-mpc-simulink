function xk1 = maglev_f_base(xk, uk)
    Mb = evalin('base','Mb'); Km = evalin('base','Km'); g = evalin('base','g');
    Ti = evalin('base','Ti'); Ts = evalin('base','Ts'); tau_i = Ti;
    xb = xk(1); v = xk(2); i = xk(3); ic = uk(1);
    xb_safe = max(xb,5e-4);
    vdot = -g - (Km*i^2)/(2*Mb*xb_safe^2);
    idot = (ic - i)/tau_i;
    xk1 = [xb + Ts*v; v + Ts*vdot; i + Ts*idot];
end
