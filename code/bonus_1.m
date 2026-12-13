%% RBE 502 Project 2, Bonus Task 1: workspace control 

clc; clear; close all;
here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here,'generated_dynamics'));

%% Parameters 
R = load(fullfile(here,'Identification','identification_result.mat'));
params = R.x_opt_vec(:);
p  = [R.p(1:6); params(1:16); R.id_info.g];
pf = params(17:20);

%% Timing and initial state
Ts = 0.01; tf = 10;
t = 0:Ts:tf; N = numel(t);
q0 = [0; 0; 0; pi/4];

%% Gains: Trying critically damped, wn = 10 rad/s 
wn = 10;
Kp = wn^2*eye(4);
Kd = 2*wn*eye(4);

%% Desired trajectory,horizontal circle twice, pitch 45 deg down
w = 2*pi/5;
xd_f      = @(t) [0.20 + 0.05*cos(w*t);  0.05*sin(w*t);       0.10; pi/4];
xd_dot_f  = @(t) [-0.05*w*sin(w*t);      0.05*w*cos(w*t);     0;    0];
xd_ddot_f = @(t) [-0.05*w^2*cos(w*t);   -0.05*w^2*sin(w*t);   0;    0];

%% Storage
q = zeros(4,N); q_dot = zeros(4,N); q(:,1) = q0;
x = zeros(4,N); xd = zeros(4,N); e = zeros(4,N);
tau = zeros(4,N); detJ = zeros(1,N);

%% Main simulation loop
for k = 1:N
   
    xd(:,k)    = xd_f(t(k));     % desired position + pitch
    xd_dot_k   = xd_dot_f(t(k));    % desired velocity
    xd_ddot_k  = xd_ddot_f(t(k));   % desired acceleration

    %2 Controller
    [tau(:,k), x(:,k), e(:,k)] = workspace_controller(q(:,k), q_dot(:,k), ...
        xd(:,k), xd_dot_k, xd_ddot_k, p, pf, Kp, Kd);

    % Save det(Ja) 
    [~, Ja] = Ja_fun(q(:,k), q_dot(:,k), p);
    detJ(k) = det(Ja);

    if k == N
        break;  
    end

    % 3 Simulate the robot for one sample (RK4) The torque is held constant during the sample.
    state = [q(:,k); q_dot(:,k)];
    k1 = robot_dynamics(state,             tau(:,k), p, pf);
    k2 = robot_dynamics(state + Ts/2 * k1, tau(:,k), p, pf);
    k3 = robot_dynamics(state + Ts/2 * k2, tau(:,k), p, pf);
    k4 = robot_dynamics(state + Ts   * k3, tau(:,k), p, pf);
    state_next = state + Ts/6 * (k1 + 2*k2 + 2*k3 + k4);

    % 4 Store the new joint pos and velocities ---
    q(:,k+1)     = state_next(1:4);
    q_dot(:,k+1) = state_next(5:8);
end

%% Metrics
pos_err = vecnorm(e(1:3,:));
idx = t >= 5;
rmse2 = sqrt(mean(pos_err(idx).^2));
fprintf('Initial position error: %.2f mm\n', 1e3*pos_err(1));
fprintf('Position RMSE, 5 <= t <= 10 s: %.4f mm\n', 1e3*rmse2);
fprintf('min |det Ja| = %.4g\n', min(abs(detJ)));

%% 1. Workspace coordinates vs desired
labels = {'x (m)','y (m)','z (m)','\phi (rad)'};
figure('Name','Workspace coordinates','Color','w');
for i = 1:4
    subplot(2,2,i); plot(t,x(i,:),'LineWidth',1.4); hold on
    plot(t,xd(i,:),'k--','LineWidth',1.1); grid on
    xlabel('Time (s)'); ylabel(labels{i}); legend('actual','desired')
end
sgtitle('Bonus 1: workspace coordinates')

%% 2. x-y path
figure('Name','x-y path','Color','w');
plot(x(1,:),x(2,:),'LineWidth',1.4); hold on
plot(xd(1,:),xd(2,:),'k--','LineWidth',1.1); axis equal; grid on
xlabel('x (m)'); ylabel('y (m)'); legend('actual','desired circle')
title('Bonus 1: end-effector path')

%% 3. Tracking errors
elabels = {'e_x (mm)','e_y (mm)','e_z (mm)','e_\phi (rad)'};
scale   = [1000 1000 1000 1];   % show position errors in mm
figure('Name','Tracking error','Color','w');
for i = 1:4
    subplot(2,2,i); plot(t,scale(i)*e(i,:),'LineWidth',1.4); grid on
    xlabel('Time (s)'); ylabel(elabels{i})
end
sgtitle(sprintf('Bonus 1: tracking error (position RMSE 5-10 s = %.3f mm)',1e3*rmse2))

%% 4. Joint positions and torques
figure('Name','Joints and torques','Color','w');
subplot(2,1,1); plot(t,q,'LineWidth',1.4); grid on
xlabel('Time (s)'); ylabel('q (rad)'); legend('q_1','q_2','q_3','q_4')
subplot(2,1,2); plot(t,tau,'LineWidth',1.4); grid on
xlabel('Time (s)'); ylabel('\tau (N m)'); legend('\tau_1','\tau_2','\tau_3','\tau_4')
sgtitle('Bonus 1: joint positions and control torques')

%% 5. det Ja
figure('Name','det Ja','Color','w');
plot(t,detJ,'LineWidth',1.4); grid on
xlabel('Time (s)'); ylabel('det J_a(q)')
title('Bonus 1: distance from singularity')


function state_dot = robot_dynamics(state, tau, p, pf)
% Takes the state [q; q_dot] and the applied torque, returns [q_dot; q_ddot].
q     = state(1:4);
q_dot = state(5:8);

M        = M_fun(q, p);                  % inertia matrix
C        = C_fun(q, q_dot, p);           % Coriolis/centrifugal matrix
G        = G_fun(q, p);                  % gravity torques
friction = ViscousFriction_fun(q_dot, pf);  % viscous friction torques

% Solve the robot equation for the joint accelerations
q_ddot = M \ (tau - C*q_dot - G - friction);

state_dot = [q_dot; q_ddot];
end
