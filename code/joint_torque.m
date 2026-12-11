function tau = joint_torque(task,q,dq,c)

    if task == 1

        tau = inverse_controller(c.p,q,c.qd,dq,c.Kp,c.Kd);

        % Viscous friction compensation
        dq_des = zeros(4,1);
        tau = tau + ViscousFriction_fun(dq_des,c.pf);

    elseif task == 2
        tau = robust_controller(q,dq,c);

    else
        error('Task must be 1 or 2.');
    end

end