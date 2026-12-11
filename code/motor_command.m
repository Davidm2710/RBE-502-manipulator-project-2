function mA = motor_command(tau,limit_mA)
% Torque (Nm) -> current (A) -> current (mA).
requested = 1000*torque_to_current(tau);
% Clamp in whole motor ticks: the course interface rounds to 2.69 mA.
maxTicks = floor(limit_mA/2.69);
ticks = round(requested/2.69);
mA = 2.69*max(-maxTicks,min(maxTicks,ticks));
end
