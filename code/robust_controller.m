function [tau,w,v,z] = robust_controller(q,dq,c)

    % Tracking errors
    e = c.qd - q;
    e_dot = -dq;

    % Combined error vector
    xi = [e; e_dot];

    % Nominal inverse dynamics controller
    v = c.Kp*e + c.Kd*e_dot;

    % Error dynamics input matrix
    D = [zeros(4); eye(4)];

    % Robust correction direction
    z = D.'*c.Q*xi;

    % Robust correction with smoothing near zero
    w = c.rho*z/max(norm(z),c.epsilon);

    % Robot dynamics
    M = M_fun(q,c.p);
    C = C_fun(q,dq,c.p);
    G = G_fun(q,c.p);

    % Desired-velocity friction compensation
    dq_des = zeros(4,1);
    F = ViscousFriction_fun(dq_des,c.pf);

    % Final control torque
    tau = M*(v+w) + C*dq + G + F;

end