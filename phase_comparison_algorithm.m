function theta_est = phase_comparison_algorithm(R0sig,R2sig)

%% 参数设置
fc = 7.9872e9;       % 信号载频7.9872GHz
c = 3e8;             % 光速
lambda = c/fc;       % 波长
d = lambda/2;        % 天线间距为半波长
theta_range = -90:0.1:90; % 角度范围（度）
N = length(theta_range); % 角度点数

%% 计算不同角度对应的相位差
phase_diff = zeros(1, N);
for i = 1:N
    theta = theta_range(i) * pi/180; % 转换为弧度
    phase_diff(i) = 2*pi*d*sin(theta)/lambda; % 计算相位差（弧度）
end

% %% 角度-相位差关系曲线
% figure('Position', [100, 100, 800, 600]);
% plot(theta_range, phase_diff*180/pi, 'LineWidth', 2);
% grid on;
% xlabel('目标角度 (度)');
% ylabel('相位差 (度)');
% title('角度-相位差关系曲线');
% set(gca, 'FontSize', 12);


phase1 = angle(R0sig);
phase2 = angle(R2sig);
phase_diff_est = mod(phase2 - phase1, 2*pi); % 估计的相位差

% 解模糊（假设角度在-90到90度之间）
ambidx=find(phase_diff_est > pi);
if ~isempty(ambidx)
    phase_diff_est(ambidx)=phase_diff_est(ambidx)-2*pi;
end

% 根据相位差估计角度
theta_est = asin(phase_diff_est*lambda/(2*pi*d)) * 180/pi;