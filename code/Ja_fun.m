function [x, Ja, Ja_dot] = Ja_fun(q, q_dot, p)
% Workspace coordinates x = [p(q); phi(q)], analytic Jacobian Ja = dx/dq
% and its time derivative Ja_dot (derived by hand, no numerical approx).
% Geometry from p(1:6) = [a0 d1 a1 d2 a2 ell_e], same as FK_fun.
a0 = p(1); d1 = p(2); a1 = p(3); d2 = p(4); a2 = p(5); le = p(6);
q1 = q(1); q2 = q(2); q3 = q(3); q4 = q(4);

s1 = sin(q1);  c1 = cos(q1);
s2 = sin(q2);  c2 = cos(q2);
s23 = sin(q2+q3);     c23 = cos(q2+q3);
s234 = sin(q2+q3+q4); c234 = cos(q2+q3+q4);

% Radial reach r and its partials
r  = a1*c2 + d2*s2 + a2*c23 + le*c234;
r2 = -a1*s2 + d2*c2 - a2*s23 - le*s234;   % dr/dq2
r3 = -a2*s23 - le*s234;                   % dr/dq3
r4 = -le*s234;                            % dr/dq4
z3 = -a2*c23 - le*c234;                   % dz/dq3
z4 = -le*c234;                            % dz/dq4  (dz/dq2 = -r)

x = [a0 + c1*r;
     s1*r;
     d1 - a1*s2 + d2*c2 - a2*s23 - le*s234;
     q2 + q3 + q4];

Ja = [-s1*r, c1*r2, c1*r3, c1*r4;
       c1*r, s1*r2, s1*r3, s1*r4;
       0,    -r,    z3,    z4;
       0,     1,     1,     1];

% Time derivatives
w1 = q_dot(1); w2 = q_dot(2);
w23 = q_dot(2) + q_dot(3);
w234 = q_dot(2) + q_dot(3) + q_dot(4);

r_d  = r2*w2 + r3*q_dot(3) + r4*q_dot(4);
r2_d = (-a1*c2 - d2*s2)*w2 - a2*c23*w23 - le*c234*w234;
r3_d = -a2*c23*w23 - le*c234*w234;
r4_d = -le*c234*w234;
z3_d = a2*s23*w23 + le*s234*w234;
z4_d = le*s234*w234;

Ja_dot = [-c1*w1*r - s1*r_d, -s1*w1*r2 + c1*r2_d, -s1*w1*r3 + c1*r3_d, -s1*w1*r4 + c1*r4_d;
          -s1*w1*r + c1*r_d,  c1*w1*r2 + s1*r2_d,  c1*w1*r3 + s1*r3_d,  c1*w1*r4 + s1*r4_d;
           0,                -r_d,                 z3_d,                z4_d;
           0,                 0,                   0,                   0];
end
