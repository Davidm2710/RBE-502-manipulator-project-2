function c = robot_settings()
% Shared model, poses, gains and limits for both tasks.
root = fileparts(mfilename('fullpath')); %the directory where this file sits ex /home/david2710/rbe502/RBE502_manipulator_project_2/code
addpath(fullfile(root,'generated_dynamics'));
R = load(fullfile(root,'Identification','identification_result.mat'));
g = R.p(:); z = R.x_opt_vec(:);
c.p = [g(1:6); z(1:16); R.id_info.g];
c.pf = z(17:20);
c.q0 = [0.1; 0.1; 0.1; 0];
c.qd = [0.50; -0.35; 0.30; 0.15];
c.duration = 10;
c.Ts = 0.04; 
c.Kp = diag([25 49 121 100]);
c.Kd = diag([10 12 20 20]); % damp ratio = kd/(2(sqrt(kp))) j1 and 4 are crit 2 and 3 are slightly under 

c.rho = 0.5;
c.epsilon = 0.005;
c.inertiaScale = 1.20;

H = [zeros(4), eye(4);
     -c.Kp,    -c.Kd];

P = eye(8);
c.Q = lyap(H.',P);
c.limit_mA = [900; 900; 900; 900];
c.low = deg2rad([-100; -90; -90; -90]);
c.high = deg2rad([100; 90; 80; 120]);
c.maxSpeed = deg2rad(150);
c.startTol = deg2rad(4);
c.dataDir = fullfile(root,'..','data');
end
