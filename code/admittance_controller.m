function [tau,pc_next,dpc_next] = admittance_controller(q,dq,pc,dpc,xd,dxd,ddxd,xd_next,dxd_next,fext,c,Ts)

a=ddxd(1:3)+fext-20*(dpc-dxd(1:3))-100*(pc-xd(1:3));
Kp = 100*eye(4);
Kd = 20*eye(4);

tau = workspace_controller(q,dq,[pc;xd(4)], ...
    [dpc;dxd(4)],[a;ddxd(4)],c.p,c.pf,Kp,Kd);

[~,J]=workspace_kinematics(q,dq,c.p);
tau=tau-J(1:3,:).'*fext;

y=[pc-xd(1:3);dpc-dxd(1:3)];
f=@(s) [s(4:6);fext-20*s(4:6)-100*s(1:3)];
k1=f(y); k2=f(y+Ts*k1/2); k3=f(y+Ts*k2/2); k4=f(y+Ts*k3);
y=y+Ts*(k1+2*k2+2*k3+k4)/6;
pc_next=xd_next(1:3)+y(1:3);
dpc_next=dxd_next(1:3)+y(4:6);
end
