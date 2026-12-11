function sim = simulate_run(task,c,Ts,limited)
% Same controller as hardware, with a simulated mechanical plant.
% limited=true models motor current limits and rounding at hardware rate.
t = 0:Ts:c.duration;
N = numel(t);
x = zeros(8,N); x(1:4,1) = c.q0;
tau = zeros(4,N);
inertiaScale = 1;
if task == 2, inertiaScale = c.inertiaScale; end
% Hold the control input for Ts; integrate the plant in 1 ms substeps.
n = round(Ts/0.001); h = Ts/n;
for k = 1:N
    z = x(:,k);
    tau(:,k) = joint_torque(task,z(1:4),z(5:8),c);
    if k == N, break; end
    applied = tau(:,k);
    if limited
        applied = current_to_torque(motor_command(applied,c.limit_mA)/1000);
    end
    for j = 1:n
        k1 = plant(z,applied,c,inertiaScale);
        k2 = plant(z+h*k1/2,applied,c,inertiaScale);
        k3 = plant(z+h*k2/2,applied,c,inertiaScale);
        k4 = plant(z+h*k3,applied,c,inertiaScale);
        z = z + h*(k1+2*k2+2*k3+k4)/6;
    end
    assert(all(isfinite(z)), 'Simulation diverged.');
    x(:,k+1) = z;
end
sim.t = t;
sim.q = x(1:4,:); sim.q_dot = x(5:8,:);
sim.qd = c.qd; sim.e = c.qd-sim.q;
sim.tau = tau;
sim.rmse = sqrt(mean(sim.e.^2,2));
sim.final_error = sim.e(:,end);
end

function dx = plant(x,tau,c,inertiaScale)
q = x(1:4); dq = x(5:8);
M = inertiaScale*M_fun(q,c.p);
C = C_fun(q,dq,c.p);
G = G_fun(q,c.p);
F = ViscousFriction_fun(dq,c.pf);
ddx = M\(tau-C*dq-G-F);
dx = [dq; ddx];
end
