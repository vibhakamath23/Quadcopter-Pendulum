%% LQR + Full-Order Observer Design (14-State System, 6 Measured Outputs)

% Load system (n = 14)
load('linear_system.mat') 
A = sys.A; B = sys.B;
n = size(A,1); % 14
m = size(B,2); % 4 control inputs

% 6-state measurement matrix (x, y, z, phi, theta, psi)
C = zeros(6, 14);
C(sub2ind([6 14], 1:6, [1 2 3 7 8 9])) = 1;
p = size(C, 1); % 6 measured outputs
D = zeros(p, m); % 6x4 feedthrough matrix matching C

%% Design LQR Controller (same as lqr_controller.m)
Q_lqr = eye(n);
Q_lqr(1:3,1:3) = 50 * Q_lqr(1:3,1:3); % position scaling
Q_lqr(4:6,4:6) = 25 * Q_lqr(4:6,4:6); % velocity scaling
Q_lqr(7:9,7:9) = 2.5 * Q_lqr(7:9,7:9); % attitude scaling
Q_lqr(10:12,10:12) = 0.75 * Q_lqr(10:12,10:12); % attitude rate scaling
Q_lqr(13,13) = 2 * Q_lqr(13,13); % pendulum position scaling
Q_lqr(14,14) = 0.5 * Q_lqr(14,14); % pendulum velocity scaling

R_lqr = eye(m);
R_lqr(1,1) = 10 * R_lqr(1,1); % total thrust scaling
R_lqr(2:4,2:4) = 0.25 * R_lqr(2:4,2:4); % rotational velocity scaling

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

cl    = eig(A - B*K);
obs_s = 2.5*real(cl) + 1i*imag(cl);          % use 2-3x, not 5x
obs_z = exp(obs_s*Ts);
Ld    = place(Ad', C', obs_z)';              % 14x6
disp(max(abs(eig(Ad - Ld*C))))               % must be < 1

save('lqr_observer.mat','K','L','Ld','C','Ts')