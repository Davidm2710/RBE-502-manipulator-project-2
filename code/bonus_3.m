% Bonus Task 3: Impedance control and required sampling-rate experiments.
c=robot_settings();
D=diag([2 2 2 0.01]); Dhigh=diag([20 20 20 0.01]);
A=simulate_interaction(3,'A',c,0.01,D);
B=simulate_interaction(3,'B',c,0.01,D);
A_high_10ms=simulate_interaction(3,'A',c,0.01,Dhigh);
A_high_1ms=simulate_interaction(3,'A',c,0.001,Dhigh);
[~,J]=workspace_kinematics(c.qd,zeros(4,1),c.p); Bmat=J\eye(4);
Mt=Bmat.'*M_fun(c.qd,c.p)*Bmat;
disp('Apparent inertia at qd:'); disp(Mt);
disp('Damping modal rates eig(Mt\\Dhigh) (1/s):'); disp(eig(Mt\Dhigh));
outdir=fullfile(c.dataDir,'bonus3'); if ~isfolder(outdir), mkdir(outdir); end
save(fullfile(outdir,'bonus3.mat'),'A','B','A_high_10ms','A_high_1ms','Mt');
plotdir=fullfile(c.dataDir,'plots','bonus3');
plot_interaction(A,plotdir,'scenario_A'); plot_interaction(B,plotdir,'scenario_B');
plot_interaction(A_high_10ms,plotdir,'scenario_A_high_10ms'); plot_interaction(A_high_1ms,plotdir,'scenario_A_high_1ms');
