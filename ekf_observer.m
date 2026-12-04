function xhat = ekf_observer(y, u_prev, obsParams, Bd, xhat0)
% Extended Kalman filter for the quadcopter-pendulum (for a MATLAB Function block, sample time Ts).
%   y      : 6x1 measurement [x y z phi theta psi] at this sample
%   u_prev : 4x1 APPLIED input from the previous sample [u_T u_phi u_theta u_psi] (through a Unit Delay)
%   obsParams, Bd, xhat0 : block parameters (NOMINAL parameter struct, discrete B from c2d, initial estimate)
% Each step: predict with the nonlinear model and last input, then correct with the new measurement.
persistent xh P started
Ts = 0.01;
if isempty(started)
    xh = xhat0; P = 1e-4*eye(14); started = false;
end
C = zeros(6,14); C(1,1) = 1; C(2,2) = 1; C(3,3) = 1; C(4,7) = 1; C(5,8) = 1; C(6,9) = 1;
W = 1e4*(Bd*Bd') + eye(14);      % process noise: fictitious input noise (LTR) + model-error allowance
V = eye(6);                      % measurement noise

if started
    % ---- predict: x(k|k-1) = F(x(k-1|k-1), u(k-1)),  P = F P F' + W
    xp = fmap(xh, u_prev, obsParams, Ts);
    Fk = zeros(14);
    d = 1e-6;
    for j = 1:14
        e = zeros(14,1); e(j) = d;
        Fk(:,j) = (fmap(xh + e, u_prev, obsParams, Ts) - xp) / d;
    end
    xh = xp;
    P = Fk*P*Fk' + W;
    P = (P + P')/2;
end
started = true;

% ---- correct with the current measurement
S = C*P*C' + V;
K = (P*C') / S;
xh = xh + K*(y - C*xh);
P = (eye(14) - K*C)*P;
xhat = xh;
end

function xn = fmap(x, u, prm, Ts)
% one sample of the nonlinear model: 2 RK4 substeps with the input held
h = Ts/2; xn = x;
for i = 1:2
    k1 = dyn(xn, u, prm); k2 = dyn(xn + h/2*k1, u, prm);
    k3 = dyn(xn + h/2*k2, u, prm); k4 = dyn(xn + h*k3, u, prm);
    xn = xn + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end

function dx = dyn(s, in, P)
% same equations as the 'drone' MATLAB Function block
m = P.m; mp = P.mp; M = m + mp; l = P.l; kD = P.kD; g = P.g;
Ixx = P.Ixx; Iyy = P.Iyy; Izz = P.Izz;
xd = s(4); yd = s(5); zd = s(6);
phi = s(7); th = s(8); psi = s(9); p = s(10); q = s(11); r = s(12); al = s(13); ald = s(14);
ut = in(1);
Fx = (cos(psi)*sin(th)*cos(phi) + sin(psi)*sin(phi))*ut;
Fy = (sin(psi)*sin(th)*cos(phi) - cos(psi)*sin(phi))*ut;
Fz = (cos(th)*cos(phi))*ut;
xdd = ((m + mp*cos(al)^2)*(Fx - kD*xd) - mp*sin(al)*cos(al)*(Fz - kD*zd) + m*mp*l*ald^2*sin(al))/(m*M);
ydd = (Fy - kD*yd)/m;
zdd = ((m + mp*sin(al)^2)*(Fz - kD*zd) - mp*sin(al)*cos(al)*(Fx - kD*xd) + m*mp*l*ald^2*cos(al))/(m*M) - g;
dx = [xd; yd; zd; xdd; ydd; zdd;
      p + q*sin(phi)*tan(th) + r*cos(phi)*tan(th);
      q*cos(phi) - r*sin(phi);
      (q*sin(phi) + r*cos(phi))/cos(th);
      in(2)/Ixx + (Iyy - Izz)/Ixx*q*r;
      in(3)/Iyy + (Izz - Ixx)/Iyy*p*r;
      in(4)/Izz + (Ixx - Iyy)/Izz*p*q;
      ald;
      (-Fx*cos(al) + Fz*sin(al) + kD*xd*cos(al) - kD*zd*sin(al))/(M*l)];
end
