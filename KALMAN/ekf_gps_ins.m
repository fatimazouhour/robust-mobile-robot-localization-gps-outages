clear all
close all
clc

load kf_input.mat
gps_available = logical(gps_available); 

N  = length(time_hist);
dt = 0.05; 

%sensor sign conventions
Sigma = [-1 0; 0 -1];

%% measurements and inputs
y = [gps_x_hist; gps_y_hist]; %q x N
u = [Sigma*[accelX_hist; accelY_hist]; 
     gyro_r_hist];            
x_true = [true_x_hist; true_y_hist];

%% model, (position and velocity in the world frame)
Rot  = @(th) [cos(th) -sin(th); sin(th)  cos(th)];

C = [1 0 0 0 0;
     0 1 0 0 0];

[q,n] = size(C);
m = size(u,1);

%% nonholonomic constraint (pseudo-measurement)
use_nh = true;

%% noise matrices
sigma_gps = 0.3162; 
sigma_acc = 0.05;     
sigma_gyr = 0.0107;   
sigma_nh  = 0.05;

Vu  = diag([sigma_acc^2, sigma_acc^2, sigma_gyr^2]); %input noise covariance, m x m
V2  = sigma_gps^2*eye(q); % gps noise covariance, q x q
Vnh = sigma_nh^2;  %pseudo-measurement noise

%% initialization
x_h(:,1) = [y(:,1); 0; 0; initial_heading];  %first gps fix, robot at rest, initial heading
P{1} = diag([sigma_gps^2, sigma_gps^2, 0.1^2, 0.1^2, 0.1^2]);

%% EKF loop (predictor-corrector)
for t = 1:N

    x_c= x_h(:,t); 
    P_c= P{t}; 

    %correction only when available
    if gps_available(t)
        e(:,t)= y(:,t) - C*x_c;
        S{t} = C*P_c*C' + V2;                         
        K0{t} = P_c*C'*inv(S{t});                       
        x_c = x_c + K0{t}*e(:,t);
        P_c = (eye(n)-K0{t}*C)*P_c*(eye(n)-K0{t}*C)' + K0{t}*V2*K0{t}';    % joseph form
        nis(t)= e(:,t)'*inv(S{t})*e(:,t);
    else
        e(:,t)= NaN(q,1);
        nis(t) = NaN;
    end

    %correction
    if use_nh
        th = x_c(5);
        h= [-sin(th) cos(th)]*x_c(3:4);
        H= [0 0 -sin(th) cos(th) -cos(th)*x_c(3)-sin(th)*x_c(4)];
        Snh = H*P_c*H' + Vnh;
        Knh = P_c*H'*inv(Snh);
        x_c = x_c + Knh*(0 - h);
        P_c = (eye(n)-Knh*H)*P_c*(eye(n)-Knh*H)' + Knh*Vnh*Knh';
    end

    x_c(5) = atan2(sin(x_c(5)), cos(x_c(5)));           % wrap theta to (-pi,pi]
    x_f(:,t)= x_c;
    P0{t} =(P_c + P_c')/2;

    %prediction of t+1 with the imu sample t (acceleration over [t, t+1])
    if t < N
        th  = x_f(5,t);
        a_b = u(1:2,t);
        a_w = Rot(th)*a_b;  %world frame d(R*a_b)/dtheta = [-a_w(2); a_w(1)]
        A = [1 0 dt 0  -0.5*dt^2*a_w(2);
             0 1 0  dt  0.5*dt^2*a_w(1);
             0 0 1  0  -dt*a_w(2);
             0 0 0  1   dt*a_w(1);
             0 0 0  0  1];
        B = [0.5*dt^2*cos(th)  -0.5*dt^2*sin(th)  0;
             0.5*dt^2*sin(th)  0.5*dt^2*cos(th)  0;
             dt*cos(th)  -dt*sin(th)        0;
             dt*sin(th)    dt*cos(th)        0;
             0  0   dt];

        x_h(:,t+1) = [x_f(1:2,t) + x_f(3:4,t)*dt + 0.5*a_w*dt^2;
                      x_f(3:4,t) + a_w*dt;
                      x_f(5,t)   + u(3,t)*dt];
        P{t+1} = A*P0{t}*A' + B*Vu*B';
    end
end

%% RMSE 
out = find(~gps_available);
N0_vector = [0, 20, 100];

for ind = 1:length(N0_vector)
    N0 = N0_vector(ind);
    for k = 1:q
        RMSE_xf(k,ind)  = norm(x_true(k,N0+1:N) - x_f(k,N0+1:N))/sqrt(N-N0);
        ok = N0 + find(gps_available(N0+1:N));
        RMSE_gps(k,ind) = norm(x_true(k,ok) - y(k,ok))/sqrt(length(ok));
    end
end
RMSE_pos_xf  = sqrt(sum(RMSE_xf.^2,1));
RMSE_pos_gps = sqrt(sum(RMSE_gps.^2,1));
RMSE_pos_out = norm(x_true(:,out) - x_f(1:2,out),'fro')/sqrt(length(out));
err_end_out  = norm(x_true(:,out(end)) - x_f(1:2,out(end)));

N0_vector
RMSE_xf, RMSE_pos_xf, RMSE_pos_gps
RMSE_pos_out, err_end_out
mean_nis = mean(nis(~isnan(nis)))  

%% plots
T = time_hist;

figure, hold on, grid on, axis equal
plot(y(1,gps_available), y(2,gps_available), 'r.', 'MarkerSize', 4)
plot(x_true(1,:), x_true(2,:), 'g', 'LineWidth', 1.5)
plot(x_f(1,:), x_f(2,:), 'b--', 'LineWidth', 1.2)
plot(ins_x_hist, ins_y_hist, 'm-.')
plot(x_true(1,out), x_true(2,out), 'kx', 'MarkerSize', 3)
legend('gps', 'truth', 'EKF-1', 'raw INS', 'outage'), xlabel('x (m)'), ylabel('y (m)')
title('EKF-1: GPS + INS + nonholonomic constraint')

for t = 1:N
    sigma_xf(:,t) = sqrt(diag(P0{t}));
end
for k = 1:q
    figure, plot(T, x_true(k,:)-x_f(k,:), 'b', T, 3*sigma_xf(k,:), 'k--', T, -3*sigma_xf(k,:), 'k--'), grid on
    xlabel('t (s)'), title(['EKF-1 error on p_', num2str(k), ' and \pm3\sigma'])
end

%% sign check
th_true = unwrap(atan2(diff(true_y_hist), diff(true_x_hist)));
th_plus  = initial_heading + cumsum(gyro_r_hist(1:N-1))*dt;
th_minus = initial_heading - cumsum(gyro_r_hist(1:N-1))*dt;
heading_err_end = [th_plus(end) - th_true(end), th_minus(end) - th_true(end)]   % [+r, -r]

figure, plot(T(1:N-1), th_true, 'g', T(1:N-1), th_plus, 'b--', T(1:N-1), th_minus, 'r-.'), grid on
legend('true', '+gyro', '-gyro'), xlabel('t (s)'), ylabel('\theta (rad)'), title('gyro sign check')

%% save for the fusion
kf1 = struct('t', time_hist, 'pos', x_f(1:2,:), 'vel', x_f(3:4,:), 'theta', x_f(5,:), ...
             'P', cat(3,P0{:}), 'gps_available', gps_available, 'truth', x_true);
save('kf1_output.mat', 'kf1');
