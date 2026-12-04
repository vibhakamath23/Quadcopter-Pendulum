p.m = 1.587;        % kg, quadcopter mass
p.mp = 0.25;        % kg, pendulum mass
p.g = 9.8065;       % m/s^2, gravitational acceleration
p.A = 0.0625;       % m^2, reference area for drag
p.rho = 1.225;      % kg/m^3, air density
p.R = 0.127;        % m, propeller radius
p.Ar = pi * p.R^2;  % m^2, propeller disk area
p.L = 0.243;        % m, distance from center of mass to each rotor
p.l = 0.5;          % m, pendulum length
p.k = 3.17 * 10^-5; % N*s^2, thrust coefficient
p.b = 7.69 * 10^-7; % N*m*s^2, rotor drag coefficient
p.Ixx = 0.0213;     % kg*m^2, body inertia about x_B
p.Iyy = 0.0213;     % kg*m^2, body inertia about y_B
p.Izz = 0.0282;     % kg*m^2, body inertia about z_B
p.kD = 0.25;        % kg/s, linear translation drag coefficient
p.omegaMax = 500;              % rad/s
p.w2Max = p.omegaMax^2;        % saturation acts on omega^2
p.w2Min = -p.omegaMax^2;                   
p.Ts    = 0.01;

p.omega2u = [p.k p.k p.k p.k; p.L*p.k 0 -p.L*p.k 0; 0 p.L*p.k 0 -p.L*p.k; p.b -p.b p.b -p.b];
p.u2omega = inv(p.omega2u);    

% 8 competition points 
% needs to be reordered for shortest path 

p.wp = [3  3  7  8  8  9  6  5  0;
        2  8  9  2  3  6  5  1  0;
        3   3  10   9   5   5   4   1   0];
p.nwp = size(p.wp,2);

p.waypointx = p.wp(1, :);
p.waypointy = p.wp(2, :);
p.waypointz = p.wp(3, :);

% save parameters
projRoot = fileparts(fileparts(mfilename('fullpath')));   % project folder (this file is one level down)
save(fullfile(projRoot, 'Parameters', 'parameters.mat'), 'p')