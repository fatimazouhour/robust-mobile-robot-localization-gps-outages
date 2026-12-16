clear all
close all
clc

%complementary fusion of EKF-1 (GPS+INS) and EKF-2 (GPS+odometer)
%paper: x_c = alpha_1*x_kf1 + alpha_2*x_kf2,  alpha_1 + alpha_2 = 1

load kf1_output.mat
load kf2_output.mat
load kf_input.mat
gps_available = logical(gps_available);

N  = length(time_hist);

x1 = kf1.pos;  
x2 = kf2.pos; 

P1 = kf1.P(1:2,1:2,:);
P2 = kf2.P(1:2,1:2,:); 

x_true = [true_x_hist; true_y_hist];
out = find(~gps_available);

%% fusion loop
for t = 1:N
    P_c{t} = inv(inv(P1(:,:,t)) + inv(P2(:,:,t)));
    W1{t} = P_c{t}*inv(P1(:,:,t));
    W2{t}= P_c{t}*inv(P2(:,:,t));   %eye(2) - W1{t}
    x_c(:,t)= W1{t}*x1(:,t) + W2{t}*x2(:,t);
end

%% RMSE for outage only
est= {x1, x2, x_c};
names={'EKF-1', 'EKF-2', 'fusion'};
N0_vector= [0, 20, 100];

for k = 1:length(est)
    for ind = 1:length(N0_vector)
        N0 = N0_vector(ind);
        RMSE(k,ind) = norm(x_true(:,N0+1:N) - est{k}(:,N0+1:N),'fro')/sqrt(N-N0);
    end
    RMSE_out(k,1) = norm(x_true(:,out) - est{k}(:,out),'fro')/sqrt(length(out));
end

fprintf('\n%-10s %8s %8s %8s %10s\n', 'RMSE [m]', 'N0=0', 'N0=20', 'N0=100', 'outage');

for k = 1:length(est)
    fprintf('%-10s %8.3f %8.3f %8.3f %10.3f\n', names{k}, RMSE(k,:), RMSE_out(k));
end

%% plots
T = time_hist;
for t = 1:N
    w1_xx(t) = W1{t}(1,1);
    w1_yy(t) = W1{t}(2,2);
end

figure, plot(T, w1_xx, 'b', T, w1_yy, 'r--'), grid on
legend('W1(1,1)', 'W1(2,2)'), xlabel('t (s)'), ylabel('weight on EKF-1'), title('fusion weights')

figure, hold on, grid on, axis equal
plot(x_true(1,:), x_true(2,:), 'g', 'LineWidth', 1.5)
plot(x1(1,:), x1(2,:), 'r-.', x2(1,:), x2(2,:), 'b--')
plot(x_c(1,:), x_c(2,:), 'k', 'LineWidth', 1.2)
plot(x_true(1,out), x_true(2,out), 'mx', 'MarkerSize', 3)
legend('truth', 'EKF-1', 'EKF-2', 'fusion', 'outage'), xlabel('x (m)'), ylabel('y (m)')
title('complementary fusion with covariance weights')

%% save
x_fused = x_c(1,:);
y_fused = x_c(2,:);
save('fusion_output.mat', 'x_fused', 'y_fused', 'x_c', 'P_c');

% position error over time, outages shaded
err1 = vecnorm(x_true - x1);
err2 = vecnorm(x_true - x2);
errc = vecnorm(x_true - x_c);

figure, hold on, grid on
ytop = 1.05*max(err2);
area(T, ytop*~gps_available, 'FaceColor', [0.9 0.9 0.9], 'EdgeColor', 'none')
plot(T, err1, 'r', T, err2, 'b', T, errc, 'k', 'LineWidth', 1.2)
ylim([0 ytop]), xlabel('t (s)'), ylabel('position error (m)')
legend('GPS outage', 'EKF-1', 'EKF-2', 'fusion'), title('Position error')
