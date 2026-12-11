function [tau, x, e] = workspace_controller(q, q_dot, xd, xd_dot, xd_ddot, p, pf, Kp, Kd)

%   Mt*xdd + Ct*xd + Nt = F,  tau = Ja' * F
%   F = Mt*(xd_ddot + Kd*e_dot + Kp*e) + Ct*x_dot + Nt,  e = xd - x

[x, Ja, Ja_dot] = Ja_fun(q, q_dot, p);
assert(rcond(Ja) > 1e-8, 'Ja(q) is (near) singular.');

M  = M_fun(q, p);
C  = C_fun(q, q_dot, p);
G  = G_fun(q, p);
Fv = ViscousFriction_fun(q_dot, pf);

Jinv = inv(Ja);
Mt = Jinv' * M * Jinv;
Ct = Jinv' * (C - M*Jinv*Ja_dot) * Jinv;
Nt = Jinv' * (G + Fv);

x_dot = Ja*q_dot;
e     = xd - x;
e_dot = xd_dot - x_dot;

F   = Mt*(xd_ddot + Kd*e_dot + Kp*e) + Ct*x_dot + Nt;
tau = Ja' * F;
end
