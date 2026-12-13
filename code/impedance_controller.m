function tau = impedance_controller(q,dq,xd,dxd,ddxd,c,D)
% Torque-level impedance.
[x,J,Jdot]=workspace_kinematics(q,dq,c.p);
assert(rcond(J)>1e-8,'Workspace Jacobian singular.');
B=J\eye(4);
M=M_fun(q,c.p); C=C_fun(q,dq,c.p); G=G_fun(q,c.p);
F=ViscousFriction_fun(dq,c.pf);
Mt=B.'*M*B;
Ct=B.'*(C-M*B*Jdot)*B;
Nt=B.'*(G+F);
K=diag([100 100 100 1]);
W=Mt*ddxd+Ct*dxd+Nt+K*(xd-x)+D*(dxd-J*dq);
tau=J.'*W;
end
