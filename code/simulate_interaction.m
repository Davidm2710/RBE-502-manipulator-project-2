function s = simulate_interaction(task,scenario,c,Ts,D)
% Adapted from the course forward_dynamics.m RK4 simulation.
% Hold torque for Ts; evaluate external force at every RK4 stage.
t = 0:Ts:10;
N = length(t);
q = zeros(4,N);
q_dot = zeros(4,N);
tau_k = nan(4,N);
if scenario == 'A'
    q(:,1) = c.qd;
else
    q(:,1) = [0;0;0;pi/4];
end
pc = FK_fun(q(:,1),c.p(1:6));
dpc = zeros(3,1);
s.x = nan(4,N); s.xd = s.x;
s.pc = nan(3,N); s.f = nan(3,N);
s.complete = true;
n = 10; h = Ts/n;

for k = 1:N
    % Control action at the current state
    [x,J] = workspace_kinematics(q(:,k),q_dot(:,k),c.p);
    [xd,dxd,ddxd] = reference(t(k),scenario,c);
    fext = external_force(t(k),x,scenario);
    s.x(:,k) = x; s.xd(:,k) = xd; s.f(:,k) = fext;
    if task == 2
        s.pc(:,k) = pc;
    end
    if rcond(J)<1e-8 || any(~isfinite([q(:,k);q_dot(:,k)]))
        s.complete = false; break;
    end
    if task == 2
        [xdn,dxdn] = reference(t(k)+Ts,scenario,c);
        [tau_k(:,k),pc,dpc] = admittance_controller(q(:,k),q_dot(:,k),pc,dpc,xd,dxd,ddxd,xdn,dxdn,fext,c,Ts);
    else
        tau_k(:,k) = impedance_controller(q(:,k),q_dot(:,k),xd,dxd,ddxd,c,D);
    end
    if k == N, break; end

    % RK4 integration on x = [q; q_dot], as in forward_dynamics.m
    xk = [q(:,k);q_dot(:,k)];
    f = @(time,x) plant(time,x,tau_k(:,k),c,scenario);
    for j = 1:n
        tj = t(k)+(j-1)*h;
        k1 = f(tj,xk);
        k2 = f(tj+0.5*h,xk+0.5*h*k1);
        k3 = f(tj+0.5*h,xk+0.5*h*k2);
        k4 = f(tj+h,xk+h*k3);
        xk = xk+(h/6)*(k1+2*k2+2*k3+k4);
        % Stop a divergent simulation rather than plot invalid data.
        if any(~isfinite(xk)) || max(abs(xk(5:8)))>100 || max(abs(xk(1:4)))>2*pi
            s.complete = false; break;
        end
    end
    if ~s.complete, break; end
    q(:,k+1) = xk(1:4);
    q_dot(:,k+1) = xk(5:8);
end

s.t = t(1:k); s.q = q(:,1:k); s.dq = q_dot(:,1:k);
s.x = s.x(:,1:k); s.xd = s.xd(:,1:k); s.pc = s.pc(:,1:k);
s.f = s.f(:,1:k); s.tau = tau_k(:,1:k);
s.task = task; s.scenario = scenario; s.Ts = Ts; s.D = D;
if ~s.complete
    fprintf('Bonus %d scenario %s, Ts=%g: stopped near %.3f s (divergence or singularity).\n',task,scenario,Ts,s.t(end));
elseif scenario == 'A'
    ix = s.t>=5 & s.t<6;
    disp('Mean position deviation during final second of push (m):');
    disp(mean(s.x(1:3,ix)-s.xd(1:3,ix),2));
else
    fprintf('Peak sampled contact force: %.5f N\n',max(abs(s.f(2,:))));
    fprintf('Maximum sampled penetration: %.5f m\n',max(max(s.x(2,:)-0.03,0)));
end
end

function dx = plant(t,x,tau,c,scenario)
% Course forward dynamics with the added external torque Jp'*fext.
q = x(1:4); dq = x(5:8);
[pose,J] = workspace_kinematics(q,dq,c.p);
fext = external_force(t,pose,scenario);
dx = [dq;
    M_fun(q,c.p) \ (tau + J(1:3,:).'*fext ...
    - C_fun(q,dq,c.p)*dq ...
    - G_fun(q,c.p) ...
    - ViscousFriction_fun(dq,c.pf))];
end

function fext = external_force(t,x,scenario)
fext = zeros(3,1);
if scenario == 'A'
    if t>=2 && t<6, fext(3) = -2; end
else
    fext(2) = -1000*max(0,x(2)-0.03);
end
end

function [xd,dxd,ddxd] = reference(t,scenario,c)
if scenario == 'A'
    xd = [FK_fun(c.qd,c.p(1:6));sum(c.qd(2:4))];
    dxd = zeros(4,1); ddxd = zeros(4,1);
else
    w = 2*pi/5;
    xd = [0.20+0.05*cos(w*t);0.05*sin(w*t);0.10;pi/4];
    dxd = [-0.05*w*sin(w*t);0.05*w*cos(w*t);0;0];
    ddxd = [-0.05*w^2*cos(w*t);-0.05*w^2*sin(w*t);0;0];
end
end
