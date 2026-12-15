function [ClusterCenter_pos]= CLUSTER(tempsig,R0sig, R2sig,deltR,OS_alpha, epsilon, MinPts,frameID)
% 功能：对每帧信号进行OS检测和DBSCAN聚类
% 输入：
%   tempsig - 帧信号
%   R0sig, R2sig - 天线R0和R2的帧信号
%   deltR - 距离分辨率
%   OS_alpha - OS检测的调节阈值因子
%   epsilon - DBSCAN邻域半径
%   MinPts - DBSCAN最小点数
%   frameID - 帧号
% 输出：
%   ClusterCenter_pos - 每簇中心点坐标
%%%%%%%%%%%%%%%%%%%%

ClusterCenter_pos = []; % 聚类每簇中心位置

% OS检测
[y, thresholdOS] = detectorOS(tempsig, OS_alpha);
idx = find(y == true);
% idx(idx > 55) = []; % 超过距离的点剔除

% figure(3);plot(tempsig/max(tempsig), 'LineWidth', 2);hold on;
% plot(thresholdOS, 'LineWidth', 2);
% hold off;

% 相位比较算法
theta_est = phase_comparison_algorithm(R0sig(idx), R2sig(idx));

% 计算位置
y_pos = idx.' * deltR .* cosd(theta_est);
x_pos = idx.' * deltR .* sind(theta_est);
X = [x_pos, y_pos];

% DBSCAN聚类
[IDX, isNoise] = DBSCAN(X, epsilon, MinPts);

% cla;
% figure(10);
% PlotClusterinResult(X, IDX);
% xlim([-3,3]);
% ylim([0,4]);
% hold on;

% 获取所有簇的编号（排除噪声点0）
uniqueIDX = unique(IDX);
clusterIDX = uniqueIDX(uniqueIDX ~= 0);

% 循环遍历每个簇
for k = 1:length(clusterIDX)
    currentIDX = clusterIDX(k);

    % 获取当前簇的所有点
    clusterPoints = X(IDX == currentIDX, :);

    % 计算簇的中心点
    temp = mean(clusterPoints, 1);
    ClusterCenter_pos = [ClusterCenter_pos;[temp,frameID]];
    % plot(temp(:,1),temp(:,2),'.','markersize',30);
end

% xlabel('横向距离(m)');
% ylabel('距离(m)');
% text(x_pos+0.1,y_pos,['帧号:',num2str(frameID)], 'FontSize', 12);
% hold off;




