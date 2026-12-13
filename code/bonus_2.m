% Bonus Task 2: Admittance control in simulation only.
c=robot_settings();
A=simulate_interaction(2,'A',c,0.01,[]);
B=simulate_interaction(2,'B',c,0.01,[]);
outdir=fullfile(c.dataDir,'bonus2'); if ~isfolder(outdir), mkdir(outdir); end
save(fullfile(outdir,'bonus2.mat'),'A','B');
plotdir=fullfile(c.dataDir,'plots','bonus2');
plot_interaction(A,plotdir,'scenario_A'); plot_interaction(B,plotdir,'scenario_B');
