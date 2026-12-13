function plot_interaction(s,outdir,label)
% One figure per scenario, with all required plots as subplots.
if ~isfolder(outdir), mkdir(outdir); end
f = figure('Name',strrep(label,'_',' '),'NumberTitle','off', ...
    'Color','w','Position',[100 100 1400 760]);
cols = 3;
if s.scenario == 'B', cols = 4; end
names = {'X','Y','Z'};

% Position: one subplot per workspace axis.
for i = 1:3
    subplot(2,cols,i);
    plot(s.t,s.xd(i,:),'k--','DisplayName','Desired'); hold on
    if s.task == 2
        plot(s.t,s.pc(i,:),'-.','Color',[0.85 0.33 0.10], ...
            'DisplayName','Compliant');
    end
    plot(s.t,s.x(i,:),'Color',[0 0.45 0.74],'DisplayName','Actual');
    title([names{i} ' position']); ylabel([names{i} ' (m)']);
    xlabel('Time (s)'); grid on; legend('Location','best');
end

% Pitch, external force, and joint torques.
subplot(2,cols,4);
plot(s.t,s.xd(4,:),'k--'); hold on
plot(s.t,s.x(4,:),'Color',[0 0.45 0.74]);
title('Pitch'); xlabel('Time (s)'); ylabel('Pitch (rad)');
grid on; legend('Desired','Actual','Location','best');

subplot(2,cols,5);
colororder([0 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19]);
plot(s.t,s.f.'); title('External force'); xlabel('Time (s)');
ylabel('Force (N)'); grid on; legend('F_x','F_y','F_z','Location','best');

subplot(2,cols,6);
colororder([0 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56]);
plot(s.t,s.tau.'); title('Joint torques'); xlabel('Time (s)');
ylabel('Torque (N m)'); grid on;
legend('Joint 1','Joint 2','Joint 3','Joint 4','Location','best');

if s.scenario == 'B'
    subplot(2,cols,[7 8]);
    plot(s.xd(1,:),s.xd(2,:),'k--','DisplayName','Desired circle'); hold on
    plot(s.x(1,:),s.x(2,:),'Color',[0 0.45 0.74],'DisplayName','Actual path');
    yline(0.03,'r--','DisplayName','Wall'); axis equal; grid on;
    title('End-effector path'); xlabel('X (m)'); ylabel('Y (m)');
    legend('Location','best');
end

heading = sprintf('Bonus %d - %s',s.task,strrep(label,'_',' '));
if ~s.complete
    heading = sprintf('%s (stopped at %.3f s)',heading,s.t(end));
end
sgtitle(heading,'Color','k','FontWeight','bold');

% Light mode, including axes, text, and legends.
set(findall(f,'Type','axes'),'Color','w','XColor','k','YColor','k', ...
    'FontSize',11,'LineWidth',0.8);
set(findall(f,'Type','text'),'Color','k');
set(findall(f,'Type','line'),'LineWidth',1.6);
set(findall(f,'Type','legend'),'Color','w','TextColor','k','EdgeColor',[0.5 0.5 0.5]);

% Same three export formats as the main robot experiments.
drawnow;
savefig(f,fullfile(outdir,[label '.fig']));
exportgraphics(f,fullfile(outdir,[label '.png']), ...
    'Resolution',300,'BackgroundColor','white');
exportgraphics(f,fullfile(outdir,[label '.pdf']), ...
    'ContentType','vector','BackgroundColor','white');
fprintf('Plots saved to: %s\n',outdir);
end
