function [rmse, final_error, e] = show_joint_errors(t, q, qd, label)
% Call right after either robot run, using every valid logged sample.
% t in seconds, q in radians (4 by N), qd in radians (4 by 1).
% If the raw position log is N by 4 in degrees, pass deg2rad(q_raw.').
if nargin < 4
    label = 'Joint tracking';
end
t = t(:).';
assert(~isempty(t) && isequal(size(q),[4 numel(t)]) && numel(qd)==4, ...
    'Use one column per logged time, four joint rows, and a constant target.');
assert(all(isfinite(q(:))) && all(isfinite(qd(:))) && ...
       all(isfinite(t)) && all(diff(t)>0), 'Check log values and timestamps.');

e = qd(:) - q;
rmse = sqrt(mean(e.^2, 2));        % average over columns, keeping four rows
final_error = e(:,end);            % keep the sign
fprintf('\n%s | %d samples | logged span %.4f s\n', label, numel(t), t(end)-t(1));
fprintf('Joint     RMSE (rad)       Final error (rad)\n');
for i = 1:4
    fprintf('  %d       %.8e     %+.8e\n', i, rmse(i), final_error(i));
end
figure('Name',[char(label) ' - tracking error'],'Color','w');
plot(t-t(1), e.', 'LineWidth',1.4);
grid on
xlabel('Elapsed time (s)')
ylabel('Desired minus measured angle (rad)')
title([char(label) ' - tracking error'])
legend('Joint 1','Joint 2','Joint 3','Joint 4','Location','best')
drawnow
end
