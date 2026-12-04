%% LQR + Full-Order Observer Design (14-State System, 6 Measured Outputs)
projRoot = fileparts(fileparts(mfilename('fullpath')));   % project folder (this file is one level down)
addpath(projRoot); setup_paths();                           % adds Controllers, Models, Parameters, ... to the path

% Load system (n = 14)
load(fullfile(projRoot, 'Models', 'linear_system.mat'))
A = sys.A; B = sys.B;
n = size(A,1); % 14
m = size(B,2); % 4 control inputs

% 6-state measurement matrix (x, y, z, phi, theta, psi)
C = zeros(6, 14);
C(sub2ind([6 14], 1:6, [1 2 3 7 8 9])) = 1;
ny = size(C, 1); % 6 measured outputs (not "p", which would clobber the parameter struct)
D = zeros(ny, m); % 6x4 feedthrough matrix matching C

%% Design LQR Controller
% Weights tuned for minimum waypoint-mission time with the observer in the loop
% (robust choice: use dmax = 0.30 in drone_simulation; ~165 s mission). Selected from a
% ~310-design search on the nonlinear model; each candidate had to finish the mission at
% dmax and dmax+0.05, and with body inertia x0.8/x1.2 and pendulum length x0.9/x1.1.
% Previous weights: Q = [100 15 2.5 0.75 2 0.75], R = [10 0.75] (169 s nominal, not robust).
Q_lqr = eye(n);
Q_lqr(1:3,1:3) = 250 * Q_lqr(1:3,1:3); % position: high -> fast final settling onto each waypoint
Q_lqr(4:6,4:6) = 70 * Q_lqr(4:6,4:6); % velocity: damping; keeps qvel/qpos ~0.3 so no overshoot
Q_lqr(7:9,7:9) = 3.5 * Q_lqr(7:9,7:9); % attitude scaling
Q_lqr(10:12,10:12) = 0.9 * Q_lqr(10:12,10:12); % attitude rate scaling
Q_lqr(13,13) = 9 * Q_lqr(13,13); % pendulum angle: high -> pendulum stays near upright, where the observer model is accurate
Q_lqr(14,14) = 0.5 * Q_lqr(14,14); % pendulum velocity scaling

R_lqr = eye(m);
R_lqr(1,1) = 3.5 * R_lqr(1,1); % total thrust: cheap -> quick altitude response
R_lqr(2:4,2:4) = 0.3 * R_lqr(2:4,2:4); % torques: cheap -> stiff, fast attitude loop

K = lqr(A, B, Q_lqr, R_lqr);

Ts = 0.01;
sysd = c2d(ss(A, B, C, 0), Ts, 'zoh');       % C = the 6x14 sensor matrix
Ad = sysd.A;  Bd = sysd.B;

% With K continuous, the sampled-data loop is stable if:
disp(max(abs(eig(Ad - Bd*K))))               % must be < 1

%% Verify Observability
if rank(obsv(A, C)) < n
    error('The system is not completely observable! Cannot design full-order observer.');
end

%% Design Full-Order Observer Gain (L) -> size 14x6
lqr_poles = pole(ss(A-B*K, B, C, D)); 

% Pole Placement (nudged slightly if any lqr_poles have exact multiplicity > 1)
observer_poles = 5 * real(lqr_poles) + 1i*imag(lqr_poles); 
L = place(A', C', observer_poles)'; 

%% Augmented 28-State Closed-Loop System
% Combined state vector z = [x; x_hat] (Size: 28x1)
A_augmented = [      A,         -B*K; 
                   L*C,    A - B*K - L*C ];

B_augmented = [B; B]; 
C_augmented = eye(2*n);   % Outputs all 28 states: [x (1:14); x_hat (15:28)]

sys_total = ss(A_augmented, B_augmented, C_augmented, zeros(2*n, m));

%% 5. Simulate Response with State-Estimation Error
x0 = ones(n, 1);       
x_hat0 = zeros(n, 1);  % Observer starts completely blind at 0
z0 = [x0; x_hat0]; 

t = 0:0.005:10; 
[z_response, t] = initial(sys_total, z0, t);

%% Data Extraction
x_actual = z_response(:, 1:14);
x_estimated = z_response(:, 15:28);
u_effort = -(K * x_estimated')';

%% Call Modified Plotting Function
plot_lin_sys_observer(t, x_actual, u_effort, x_estimated);

% Discrete observer gain via Kalman filter with loop transfer recovery (LTR).
% A pole-placed Ld (place with 2.5x LQR poles) left the pitch channel with only
% ~±2% input-gain margin, so saturation/nonlinearity destabilized the nonlinear sim.
% Fictitious process noise entering at the plant input (q*Bd*Bd') recovers
% close to the full-state LQR margins (input gain ~0.37x to 1.94x stable).
q_ltr = 1e4;                                  % 1e2-1e4 all work; larger = closer to LQR margins
W     = q_ltr*(Bd*Bd') + 1e-4*eye(n);         % process noise covariance
V     = eye(ny);                              % measurement noise covariance
Ld    = Ad * dlqe(Ad, eye(n), C, W, V);       % 14x6, predictor form: xhat+ = Ad xhat + Bd u + Ld(y - C xhat)
disp(max(abs(eig(Ad - Ld*C))))               % must be < 1

save(fullfile(projRoot, 'Controllers', 'lqr_observer.mat'), 'K', 'L', 'Ld', 'C', 'Ts')