% Task 1: required simulation, 100 Hz, 10 seconds.
c = robot_settings();
sim = simulate_run(1,c,0.01,false);
[rmse,final_error] = show_joint_errors(sim.t,sim.q,c.qd,'Task 1 simulation');
plot_run(sim);
