function [torque,e] = inverse_controller(p,q,q_d,q_dot,Kp,Kd)
% Same law as the group's Task 1. Gain matrices can be passed explicitly.
% Four-argument calls use the current shared settings.
if nargin == 4
    c = robot_settings();
    Kp = c.Kp;
    Kd = c.Kd;
end
q = q(:); q_dot = q_dot(:);
e = q_d(:) - q;
e_dot = -q_dot;
% The group's Task 1 leaves viscous friction in the plant uncompensated.
torque = M_fun(q,p)*(Kd*e_dot + Kp*e) + C_fun(q,q_dot,p)*q_dot + G_fun(q,p);
end
