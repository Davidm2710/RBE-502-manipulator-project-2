function run = run_robot(task)
% Both robot experiments use the same loop and their simulation controllers.
c = robot_settings();
reference = simulate_run(task,c,0.01,false); % report comparison
bench = simulate_run(task,c,c.Ts,true);       % hardware-rate check
peak = max(abs(1000*torque_to_current(bench.tau)),[],2);
%% 1. Connect and move to q0 using the original course code
course = '/home/david2710/rbe502/OpenManipulator-X';
addpath(course);
addpath(fullfile(course,'Communication_Code'),'-begin');
init_libraries;
assert(strcmp(which('Robot'),fullfile(course,'Communication_Code','Robot.m')), ...
    'Wrong Robot class on MATLAB path.');
assert(strcmp(input('Verify position-mode robot, support, clearance, and power cutoff. Type MOVE: ','s'),'MOVE'), ...
    'Cancelled.');
robot = Robot();
cleanup = onCleanup(@() stop_and_close(robot));
assert(all(reg(robot,1,11)==3), ...
    'Unexpected motor mode.');
assert(robot.motor2_offset==0 && robot.motor3_offset==0,'Verify motor offsets.');
% Use the more restrictive of software and motor limits.
c.limit_mA = min(c.limit_mA,2.69*reg(robot,2,38).');
c.low = max(c.low,deg2rad((reg(robot,4,52).'-2048)*360/4096+5));
c.high = min(c.high,deg2rad((reg(robot,4,48).'-2048)*360/4096-5));
assert(all(peak<=c.limit_mA) && all(c.limit_mA>0),'Simulation current exceeds limit.');
disp('Minimum simulated joint angles (deg):');
disp(rad2deg(min(bench.q,[],2)).');

disp('Maximum simulated joint angles (deg):');
disp(rad2deg(max(bench.q,[],2)).');

disp('Peak simulated joint speeds (deg/s):');
disp(rad2deg(max(abs(bench.q_dot),[],2)).');

disp('Lower joint limits (deg):');
disp(rad2deg(c.low).');

disp('Upper joint limits (deg):');
disp(rad2deg(c.high).');

if any(bench.q <= c.low | bench.q >= c.high,'all')
    error('Simulation exceeds joint position limits.');
end

if any(abs(bench.q_dot) >= c.maxSpeed,'all')
    error('Simulation exceeds joint speed limit.');
end
fprintf('Peak simulated current (mA): %s\n',mat2str(peak.',4));
robot.writeMode('p');
robot.writeTime(3);
robot.writeMotorState(true);
assert(all(reg(robot,1,64)==1),'Position torque not enabled.');
robot.writeJoints(rad2deg(c.q0.'));
assert(all(reg(robot,4,116)==round(2048+c.q0.'*4096/(2*pi))), ...
    'Position goal not accepted.');
pause(3.5);
[q,dq,~] = read_state(robot);
assert(all(abs(q-c.q0)<c.startTol) && all(abs(dq)<deg2rad(4)), ...
    'Starting position not reached.');

%% 2. Change to current mode with the arm safely supported
% The original writeMode('c') automatically enables torque. Do not use it:
% changing modes resets Goal Current to Current Limit.
run.t = []; run.q = zeros(4,0); run.q_dot = zeros(4,0);
run.current_mA = zeros(4,0); run.current_cmd_mA = zeros(4,0);
run.tau_requested = zeros(4,0); failure = [];
assert(strcmp(input('Maintain lab-approved support during transition; keep clear of moving parts. Type RUN: ','s'),'RUN'), ...
    'Cancelled.');
stopReason = '';
try
    robot.writeMotorState(false);
    assert(all(reg(robot,1,64)==0),'Torque off not confirmed.');
    robot.bulkReadWrite(1,11,0);

    pause(0.2);

    assert(all(reg(robot,1,11)==0) && all(reg(robot,1,64)==0),'Mode change failed.');
    send_current(robot,zeros(4,1));

    % Allow the supported arm to settle before applying current.
    settle = tic;
    while true
        [q,dq,I] = read_state(robot);
        check_motion(q,dq,c);
        if all(abs(q-c.q0)<c.startTol) && all(abs(dq)<deg2rad(4)), break; end
        assert(toc(settle)<5,'Supported arm did not settle at q0.');
        pause(c.Ts);
    end
    % Calculate the first limited current command before enabling torque.
    tau = joint_torque(task,q,dq,c);
    mA = motor_command(tau,c.limit_mA);

    assert(all(reg(robot,2,102)==0), ...
        'Initial current must be zero.');
    run.q0_measured = q;
    fprintf('Initial angles (deg): %s\n',mat2str(rad2deg(q.'),4));
    % Record the pre-enable measurement and first command separately.
    run.initial = struct('q',q,'dq',dq,'current_mA',I,'tau',tau,'command_mA',mA);
    robot.writeMotorState(true);

    assert(all(reg(robot,1,64)==1), ...
        'Torque not enabled.');

    start = tic;
    send_current(robot,mA);

    %% 3. Feedback control loop
    while true
        step = tic;
        % Read robot measurements
        [q,dq,I] = read_state(robot);
        t = toc(start);
        % Calculate actual sample time
        if isempty(run.t)
            interval = t;
        else
            interval = t - run.t(end);
        end
        % Record measurements
        k = numel(run.t) + 1;
        run.t(k) = t;
        run.q(:,k) = q;
        run.q_dot(:,k) = dq;
        run.current_mA(:,k) = I;
        run.current_cmd_mA(:,k) = mA;
        run.tau_requested(:,k) = nan(4,1);
        % Check joint position limits
        if any(q <= c.low | q >= c.high)
            stopReason = 'Joint position limit exceeded.';
            break;
        end
        % Check joint velocity limits
        if any(abs(dq) >= c.maxSpeed)
            stopReason = 'Joint speed limit exceeded.';
            disp(rad2deg(dq.'));
            break;
        end
        % Check measured current
        if any(abs(I) > c.limit_mA + 50)
            stopReason = 'Current limit exceeded.';
            break;
        end
        % Check feedback timing
        if interval >= 0.09
            stopReason = 'Feedback interval exceeded 90 ms.';
            break;
        end
        % Finish experiment after 10 seconds
        if t >= c.duration
            break;
        end
        % Calculate control torque
        tau = joint_torque(task,q,dq,c);
        if any(~isfinite(tau))
            stopReason = 'Invalid control torque.';
            break;
        end
        % Convert torque to saturated current
        next_mA = motor_command(tau,c.limit_mA);
        if toc(step) >= 0.09
            stopReason = 'Control deadline missed.';
            break;
        end
        if toc(start) >= c.duration
            continue;
        end
        % Send currents using the original Robot class
        msg = evalc('robot.writeCurrents(next_mA.'');');
        if ~isempty(strtrim(msg)) || ...
                getLastTxRxResult(robot.port_num,2) ~= 0
            stopReason = 'Current transmission failed.';
            run.current_cmd_mA(:,k) = nan(4,1);
            break;
        end
        mA = next_mA;
        % Record commanded torque and current
        run.tau_requested(:,k) = tau;
        run.current_cmd_mA(:,k) = mA;
        % Remind operator before torque is disabled
        if t >= 8 && (k == 1 || run.t(k-1) < 8)
            disp('Prepare for torque off.');
        end
        % Maintain desired sampling period
        while toc(step) < c.Ts && toc(start) < c.duration
        end
    end
catch err
    failure = err;
end

%% 4. Stop before saving or plotting
run.shutdownOK = stop_robot(robot);
clear cleanup % backup torque-off check and close serial port

%% 5. Save and plot the measurements
run.task = task; run.settings = c; run.reference = reference;
run.qd = c.qd; run.e = c.qd-run.q;
run.tau_sent = current_to_torque(run.current_cmd_mA/1000);
run.tau = run.tau_sent;
run.tau_measured = current_to_torque(run.current_mA/1000);
run.dt = [NaN diff(run.t)];
if isempty(run.t), run.dt = []; end
run.complete = isempty(failure) && ...
               isempty(stopReason) && ...
               run.shutdownOK && ...
               numel(run.t) > 1 && ...
               run.t(end) >= c.duration;

run.reason = stopReason;

if ~isempty(failure)
    run.reason = failure.message;
end

if ~run.shutdownOK
    run.reason = [run.reason ' Shutdown unconfirmed.'];
end
if ~isempty(run.t)
    run.rmse = sqrt(mean(run.e.^2,2));
    run.final_error = run.e(:,end);
end
if ~isfolder(c.dataDir), mkdir(c.dataDir); end
[~,tag] = fileparts(tempname(c.dataDir));
run.file = fullfile(c.dataDir,sprintf('task%d_%s.mat',task,tag));
save(run.file,'run');
fprintf('Saved: %s\n',run.file);
if ~isempty(failure), rethrow(failure); end
if ~run.complete
    fprintf('Experiment stopped: %s\n', run.reason);
    return;
end
fprintf('Average sample time: %.2f ms\n',1000*mean(diff(run.t)));
show_joint_errors(run.t,run.q,c.qd,sprintf('Task %d robot',task));
plot_run([],run);
%% Automatically save figures
[~,runName] = fileparts(run.file);

plotDir = fullfile(c.dataDir,'plots',runName);

if ~isfolder(plotDir)
    mkdir(plotDir);
end

figs = findall(groot,'Type','figure');

for i = 1:numel(figs)

    fig = figs(i);

    filename = sprintf('figure_%02d',fig.Number);

    % Save editable MATLAB figure
    savefig(fig,fullfile(plotDir,[filename '.fig']));

    % Save high-resolution image
    exportgraphics(fig,fullfile(plotDir,[filename '.png']), ...
        'Resolution',300);

    % Save PDF for LaTeX report
    exportgraphics(fig,fullfile(plotDir,[filename '.pdf']), ...
        'ContentType','vector');

end

fprintf('Plots saved to: %s\n',plotDir);
end

function [q,dq,I] = read_state(robot)
% The original course code prints communication errors instead of throwing.
msg = evalc('raw = robot.getJointsReadings();');
assert(isempty(strtrim(msg)) && isequal(size(raw),[3 4]) && all(isfinite(raw(:))), ...
    'Invalid feedback: %s',msg);
q = deg2rad(raw(1,:).'); dq = deg2rad(raw(2,:).'); I = raw(3,:).';
end

function check_motion(q,dq,c)
assert(all(q>c.low & q<c.high),'Joint approached software limit.');
assert(all(abs(dq)<c.maxSpeed),'Joint exceeded speed guard.');
end

function v = reg(robot,n,addr)
% Check printed errors and verify every motor responded to a register read.
msg = evalc('v = robot.bulkReadWrite(n,addr);');
assert(isempty(strtrim(msg)) && getLastTxRxResult(robot.port_num,2)==0, ...
    'Register read failed: %s',msg);
for id = robot.motorIDs
    assert(groupBulkReadIsAvailable(robot.groupread_num,id,addr,n),'Missing motor reply.');
end
end

function send_current(robot,mA)

    robot.writeCurrents(mA.');

    expected = round(mA.' * DX_XM430_W350.TICKS_PER_mA);
    actual = reg(robot,2,102);

    if ~isequal(expected,actual)
        disp('Commanded current (mA):');
        disp(mA.');

        disp('Expected current ticks:');
        disp(expected);

        disp('Actual current ticks:');
        disp(actual);

        error('Current command not accepted.');
    end

end

function ok = stop_robot(robot)
% Never switch operating modes until torque off has been confirmed.
ok = false;
try
    robot.writeMotorState(false);
    assert(all(reg(robot,1,64)==0),'Torque off not confirmed.');
    if any(reg(robot,1,11)~=3)
        send_current(robot,zeros(4,1));
        robot.bulkReadWrite(1,11,3); % leave next connection in position mode
        pause(0.2);
    end
    ok = all(reg(robot,1,11)==3) && all(reg(robot,1,64)==0);
    assert(ok,'Safe reconnect state not confirmed.');
catch err
    warning('RBE502:Stop','CUT POWER; inspect before reconnecting: %s',err.message);
end
end

function stop_and_close(robot)
stop_robot(robot);
try
    closePort(robot.port_num);
catch err
    warning('RBE502:Close','%s',err.message);
end
end
