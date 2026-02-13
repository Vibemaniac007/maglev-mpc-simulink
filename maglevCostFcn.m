function J = maglevCostFcn(X, U, ~, data)
% Custom cost for nlmpc: track height, penalize MV and MV rate.
% X: (Np+1)-by-nx states, U: Np-by-nu inputs, e unused, data has References and MV0.

Wy  = 1.0;    % height tracking weight
Wmv = 1e-3;   % MV magnitude
Wdu = 1e-1;   % MV rate (move suppression)

Np = size(U,1); 
J  = 0;

% handle first move vs last applied MV
if isfield(data,'MV0') && ~isempty(data.MV0)
    du_prev = U(1,1) - data.MV0(1);
else
    du_prev = 0; % safe default
end

for k = 1:Np
    yk = X(k,1);               % y = height = state #1
    rk = data.References(k,1); % reference from NMPC ref port
    uk = U(k,1);

    J = J + Wy*(yk - rk)^2 + Wmv*(uk)^2;

    if k == 1
        du = du_prev;
    else
        du = U(k,1) - U(k-1,1);
    end
    J = J + Wdu*du^2;
end
end
