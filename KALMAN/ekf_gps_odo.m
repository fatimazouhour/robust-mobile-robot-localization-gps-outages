clear all
close all
clc

load kf_input.mat
gps_available = logical(gps_available);

N  = length(time_hist);
dt = 0.05; %simulation step

%% measurements and inputs
y = [gps_x_hist;
    gps_y_hist]; % q x N

u = [odom_v_hist;
    odom_w_hist]; %[v; w], m x N

x_true = [true_x_hist; true_y_hist];         % only to compute the RMSE at the end

%% unicycle model
G = @(th) [cos(th) 0; 
           sin(th) 0;
            0 1];

C = [1 0 0;
     0 1 0];  % gps sees px, py

[q,n] = size(C);
m = size(u,1);

%% noise matrices
sigma_gps= 0.3162; % gps std(paper 4.2)
sigma_v = 0.3317; % odometer speed (paper 4.2)
sigma_w = 1; %odometer yaw rate, covers the wheel slip

Vu = diag([sigma_v^2, sigma_w^2]);% input noise covariance, m x m
V2 = sigma_gps^2*eye(q);   % measurement noise covariance, q x q

%% initialization
x_h(:,1)=[y(:,1); initial_heading]; %gps fix + initial heading
P{1} = diag([sigma_gps^2, sigma_gps^2, 0.1^2]);

%% EKF loop (predictor-corrector)
for t = 1:N

    %check only when gps is available
    if gps_available(t)
        e(:,t)= y(:,t) - C*x_h(:,t);
        S{t}= C*P{t}*C' + V2; 
        K0{t}= P{t}*C'*inv(S{t});  
        x_f(:,t)=x_h(:,t) + K0{t}*e(:,t);
        P0{t}=(eye(n)-K0{t}*C)*P{t}*(eye(n)-K0{t}*C)' + K0{t}*V2*K0{t}'; %joseph form
        nis(t)  = e(:,t)'*inv(S{t})*e(:,t); 

    else   %outage
        e(:,t)  = NaN(q,1);
        x_f(:,t) = x_h(:,t); 
        P0{t} = P{t};
        nis(t)= NaN;
    end

    x_f(3,t)= atan2(sin(x_f(3,t)), cos(x_f(3,t)));

    % prediction of t+1 with the odometer sample t+1
     if t < N
        th = x_f(3,t);
        v  = u(1,t+1);
        A  = [1  0  -v*sin(th)*dt;
              0  1  v*cos(th)*dt;
              0  0  1];
        B  = [cos(th)*dt  0;
              sin(th)*dt  0;
              0  dt];

        x_h(:,t+1) = x_f(:,t) + G(th)*u(:,t+1)*dt;
        P{t+1} = A*P0{t}*A' + B*Vu*B';
    end
end

%% RMSE cutting the first N0 samples
out = find(~gps_available); %outage samples
N0_vector = [0, 20, 100];

for ind = 1:length(N0_vector)
    N0 = N0_vector(ind);
    for k = 1:q
        RMSE_xf(k,ind)  = norm(x_true(k,N0+1:N) - x_f(k,N0+1:N))/sqrt(N-N0);
        ok = N0 + find(gps_available(N0+1:N));
        RMSE_gps(k,ind) = norm(x_true(k,ok) - y(k,ok))/sqrt(length(ok));
    end
end
RMSE_pos_xf  = sqrt(sum(RMSE_xf.^2,1));      % sqrt(RMSE_x^2 + RMSE_y^2)
RMSE_pos_gps = sqrt(sum(RMSE_gps.^2,1));
RMSE_pos_out = norm(x_true(:,out) - x_f(1:2,out),'fro')/sqrt(length(out));

N0_vector
RMSE_xf, RMSE_pos_xf, RMSE_pos_gps
RMSE_pos_out
mean_nis = mean(nis(~isnan(nis)))            % should be close to q = 2

%% plots
T = time_hist;

figure, hold on, grid on, axis equal
plot(y(1,gps_available), y(2,gps_available), 'r.', 'MarkerSize', 4)
plot(x_true(1,:), x_true(2,:), 'g', 'LineWidth', 1.5)
plot(x_f(1,:), x_f(2,:), 'b--', 'LineWidth', 1.2)
plot(odom_x_hist, odom_y_hist, 'm-.')
plot(x_true(1,out), x_true(2,out), 'kx', 'MarkerSize', 3)
legend('gps', 'truth', 'EKF-2', 'raw odometry', 'outage'), xlabel('x (m)'), ylabel('y (m)')
title('EKF-2: GPS + odometer')

for t = 1:N
    sigma_xf(:,t) = sqrt(diag(P0{t}));
end

for k = 1:q
    figure, plot(T, x_true(k,:)-x_f(k,:), 'b', T, 3*sigma_xf(k,:), 'k--', T, -3*sigma_xf(k,:), 'k--'), grid on
    xlabel('t (s)'), title(['EKF-2 error on p_', num2str(k), ' and \pm3\sigma'])
end

%% save for fusion
kf2 = struct('t', time_hist, 'pos', x_f(1:2,:), 'theta', x_f(3,:), 'P', cat(3,P0{:}), ...
             'gps_available', gps_available, 'truth', x_true);
save('kf2_output.mat', 'kf2');
