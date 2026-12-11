function plot_run(sim,run)
% plot_run(sim) or plot_run([],run). A hardware log contains its own reference.
live = nargin==2;
if live, sim=run.reference; end
fields={'q','q_dot','e','tau'};
units={'Position (rad)','Velocity (rad/s)','Error (rad)','Torque (N m)'};
for j=1:4
    figure('Name',units{j},'Color','w');
    for i=1:4
        subplot(2,2,i)
        z=sim.(fields{j});
        plot(sim.t,z(i,:),'LineWidth',1.3,'DisplayName','Simulation')
        hold on
        if j==1
            plot(sim.t,sim.qd(i)*ones(size(sim.t)),'k--','DisplayName','Target')
        end
        if live
            if j==4
                plot(run.t,run.tau_requested(i,:),'DisplayName','Requested')
                stairs(run.t,run.tau_sent(i,:),'DisplayName','Sent equivalent')
                plot(run.t,run.tau_measured(i,:),'DisplayName','Estimated from measured current')
            else
                z=run.(fields{j});
                plot(run.t,z(i,:),'LineWidth',1.1,'DisplayName','Robot')
            end
        end
        title(sprintf('Joint %d',i)); xlabel('Elapsed time (s)'); ylabel(units{j});
        grid on; legend('show','Location','best')
    end
end
end
