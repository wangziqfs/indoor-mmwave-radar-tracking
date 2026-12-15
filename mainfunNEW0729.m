clc;clear all;close all;

% 替换为实际文件路径
% fname='D:\学校\科研论文\项目\横向\纽瑞芯\数据\波形数据\2-波形3.TXT';
% fname='D:\学校\科研论文\项目\横向\纽瑞芯\数据\跟踪数据\072706.TXT';
fname='E:\大学\sscom5.13.1\会议室双人1.TXT';
% fname='D:\学校\科研论文\项目\横向\纽瑞芯\数据\跟踪数据\0802\0.3-8m来回.DAT';
% fname='D:\学校\科研论文\项目\横向\纽瑞芯\数据\跟踪数据\0802\双人，正对2m_4m圆弧.DAT';
% fname='D:\学校\科研论文\项目\横向\纽瑞芯\数据\跟踪数据\0802\静止.DAT';

[iqData_R0, iqData_R2] = parse_IQ_data(fname);

fs=2e9;
deltR=3e8*(1/fs)/2;

dataall_R0=[];
dataall_R2=[];
for kik=3:length(iqData_R0)

    % %======2 MTI==============
    R0_sig_1=iqData_R0{kik-1}.I+1j*iqData_R0{kik-1}.Q;
    R2_sig_1=iqData_R2{kik-1}.I+1j*iqData_R2{kik-1}.Q;

    R0_sig=iqData_R0{kik}.I+1j*iqData_R0{kik}.Q-R0_sig_1;
    R2_sig=iqData_R2{kik}.I+1j*iqData_R2{kik}.Q-R2_sig_1;

    dataall_R0=[dataall_R0,R0_sig];
    dataall_R2=[dataall_R2,R2_sig];
end

% myVideo = VideoWriter('.\result\2-v3--.mp4','MPEG-4');
% myVideo.FrameRate = 10;
% open(myVideo)
% fig=figure(10);

dataall_sum=abs(dataall_R0)+abs(dataall_R2); % dataall_sum - 总信号矩阵(Rn×Cn)
[Rn,Cn]=size(dataall_sum);


figure;
imagesc(db(dataall_sum));title('sum');
xlabel('帧号');
ylabel('采样点')

ALLClusterCenter_pos=[];

%OS检测的调节阈值因子
OS_alpha =2.5;

% DBSCAN聚类参数
epsilon =0.8;
MinPts = 2;
subplot
for kik=1:Cn

    tempsig=dataall_sum(:,kik);
    R0sig = dataall_R0(:, kik);
    R2sig = dataall_R2(:, kik);

    [ClusterCenter_pos] = CLUSTER(tempsig,R0sig,R2sig,deltR,OS_alpha, epsilon, MinPts,kik);

    if ~isempty (ClusterCenter_pos)
        ALLClusterCenter_pos = [ ALLClusterCenter_pos;ClusterCenter_pos];
    else
        ALLClusterCenter_pos = [ ALLClusterCenter_pos;[NaN,NaN,kik]];
    end

    %     MOV=getframe(fig);
    %     writeVideo(myVideo, MOV);

end

% close(myVideo);

% ClusterCenter_R = [sqrt(ALLClusterCenter_pos(:,1).^2+ALLClusterCenter_pos(:,2).^2),ALLClusterCenter_pos(:,3)];
%
% figure;
% imagesc(dataall_sum);hold on;
% plot(ClusterCenter_R(:,2),1/deltR*ClusterCenter_R(:,1),'r.','markersize',10);
% title('sum');
% xlabel('帧号');
% ylabel('采样点');hold off;

%% 多目标跟踪
% 参数设置
maxAge = 60;           % 最大未检测到帧数
minHits = 8;           % 确认轨迹所需的最小检测次数
maxTracks = 50;        % 最大跟踪目标数
detectionThreshold = 1.03;  % 检测关联阈值 %1.7

% 读入帧数
numFrames = Cn;
% 跟踪目标数
numTargets = 2;
targetTrajectories = cell(numTargets, 1);
allDetections = cell(numFrames, 1);

for frame = 1:size(ALLClusterCenter_pos,1)
    id = ALLClusterCenter_pos(frame, 3);    % 当前数据的ID
    xy = ALLClusterCenter_pos(frame, 1:2);    % 当前坐标 [x,y]

    % 检查当前ID是否已存在
    if id > length(allDetections) || isempty(allDetections{id})
        allDetections{id} = xy;
    else
        allDetections{id} =[allDetections{id};xy] ;
    end
end

% 删除所有含NaN的行
for id = 1:length(allDetections)
    datatemp = allDetections{id};
    allDetections{id} = datatemp(~any(isnan(datatemp), 2), :);
end

% 初始化跟踪器
tracker = initializeTracker(maxAge, minHits, maxTracks);

% 运行跟踪器
ftr=figure('Position', [100, 100, 600, 900]);

for frame = 1:numFrames
    detections = allDetections{frame};
    currentTime = frame;

    % 更新跟踪器
    [tracker, activeTracks] = updateTracker(tracker, detections, currentTime, detectionThreshold);

    % 可视化
    visualizeResults(detections, activeTracks, frame, ftr);

    % 暂停以便观察
    pause(0.1);
end


%-------------------------------------------------------------------------
% 初始化跟踪器
function tracker = initializeTracker(maxAge, minHits, maxTracks)
tracker = struct('tracks', [], ...
    'nextTrackId', 1, ...
    'maxAge', maxAge, ...
    'minHits', minHits, ...
    'maxTracks', maxTracks);
end

%-------------------------------------------------------------------------
% 更新跟踪器（修正逻辑后的版本）
function [tracker, activeTracks] = updateTracker(tracker, detections, currentTime, threshold)
    for i = 1:length(tracker.tracks)
    % 如果上一帧没匹配上（正在滑行），则大幅衰减速度
    if tracker.tracks(i).time_since_update > 0
        tracker.tracks(i).kalmanFilter.x(3:4) = tracker.tracks(i).kalmanFilter.x(3:4) * 0.5; % 速度减半
    end
    
    tracker.tracks(i).kalmanFilter = predict(tracker.tracks(i).kalmanFilter);
    tracker.tracks(i).age = tracker.tracks(i).age + 1;
    tracker.tracks(i).time_since_update = tracker.tracks(i).time_since_update + 1;
end

    tracker = deleteExpiredTracks(tracker);

    if isempty(detections)
        for i = 1:length(tracker.tracks), tracker.tracks(i).hitStreak = 0; end
        activeTracks = getActiveTracks(tracker);
        return;
    end

    if ~isempty(tracker.tracks)
        costMatrix = computeCostMatrix(tracker, detections);
        costMatrix(costMatrix > threshold) = threshold + 1; 
        [assignment, ~] = hungarianAlgorithm(costMatrix);

        assignedTracks = [];
        assignedDetections = [];

        if ~isempty(assignment)
            for i = 1:size(assignment, 1)
                trackIdx = assignment(i, 1); % 第一列是轨迹索引
                detIdx = assignment(i, 2);   % 第二列是检测点索引

                if detIdx > 0 && detIdx <= size(detections, 1) && costMatrix(trackIdx, detIdx) <= threshold
                    % 关键：用真实的 trackIdx 来更新
                    tracker.tracks(trackIdx).kalmanFilter = update(tracker.tracks(trackIdx).kalmanFilter, detections(detIdx,:)');
                    tracker.tracks(trackIdx).hits = tracker.tracks(trackIdx).hits + 1;
                    tracker.tracks(trackIdx).hitStreak = tracker.tracks(trackIdx).hitStreak + 1;
                    tracker.tracks(trackIdx).time_since_update = 0;

                    if strcmp(tracker.tracks(trackIdx).state, 'Tentative') && tracker.tracks(trackIdx).hitStreak >= tracker.minHits
                        tracker.tracks(trackIdx).state = 'Confirmed';
                    end
                    assignedTracks = [assignedTracks, trackIdx];
                    assignedDetections = [assignedDetections, detIdx];
                end
            end
        end
        % 处理未匹配到的旧轨迹：连续命中重置
        allTrackIndices = 1:length(tracker.tracks);
        unassignedTracks = setdiff(allTrackIndices, assignedTracks);
        for idx = unassignedTracks, tracker.tracks(idx).hitStreak = 0; end
        
        % 找出真正未分配的新检测点
        unassignedDetections = setdiff(1:size(detections, 1), assignedDetections);
    else
        unassignedDetections = 1:size(detections, 1);
    end

for i = 1:length(unassignedDetections)
    detIdx = unassignedDetections(i);
    currentDetPos = detections(detIdx, :)';
    
    isNearOldTrack = false;
    for k = 1:length(tracker.tracks)
        oldTrackPos = tracker.tracks(k).kalmanFilter.x(1:2);
        % 扩大抑制区到 1.5 米
        if norm(currentDetPos - oldTrackPos) < 1.3 
            isNearOldTrack = true;
            break;
        end
    end
    
    if ~isNearOldTrack && length(tracker.tracks) < tracker.maxTracks
        tracker = createNewTrack(tracker, currentDetPos, currentTime);
    end
end
    activeTracks = getActiveTracks(tracker);
end
%-------------------------------------------------------------------------
% 计算代价矩阵
function costMatrix = computeCostMatrix(tracker, detections)
    numTracks = length(tracker.tracks);
    numDetections = size(detections, 1);
    costMatrix = zeros(numTracks, numDetections);

    for i = 1:numTracks
        % 如果航迹正在丢点状态，把搜索闸门从 0.6m 临时扩大到 1.5m
        if tracker.tracks(i).time_since_update > 0
            current_gate = 1.5; 
        else
            current_gate = 0.7; % 正常跟踪时保持严谨
        end
        
        trackPos = tracker.tracks(i).kalmanFilter.x(1:2);
        for j = 1:numDetections
            dist = norm(trackPos - detections(j,:)');
            if dist > current_gate
                costMatrix(i, j) = 999; 
            else
                costMatrix(i, j) = dist;
            end
        end
    end
end

%-------------------------------------------------------------------------
% 创建新轨迹
function tracker = createNewTrack(tracker, detection, currentTime)
% 初始化状态向量 [x, y, vx, vy]
initialState = [detection; 0; 0];

% 初始化卡尔曼滤波器
dt = 0.1;  % 时间间隔

% 状态转移矩阵
F = [1 0 dt 0;
    0 1 0 dt;
    0 0 1 0;
    0 0 0 1];

% 测量矩阵
H = [1 0 0 0;
    0 1 0 0];

% 过程噪声协方差
sigma_a = 0.6;
Q = sigma_a^2 * [dt^4/4 0 dt^3/2 0;
    0 dt^4/4 0 dt^3/2;
    dt^3/2 0 dt^2 0;
    0 dt^3/2 0 dt^2];

% 测量噪声协方差
sigma_r = 0.3;
R = [sigma_r^2, 0;
    0, sigma_r^2];

% 初始化误差协方差矩阵
P = diag([0.1, 0.1, 1, 1]);%eye(4) * 1;%%

% 创建卡尔曼滤波器结构体
kf = struct('x', initialState, ...
    'P', P, ...
    'F', F, ...
    'H', H, ...
    'Q', Q, ...
    'R', R);

% 创建新轨迹结构体
newTrack = struct('kalmanFilter', kf, ...
    'id', tracker.nextTrackId, ...
    'hits', 1, ...
    'hitStreak', 1, ...
    'age', 1, ...
    'time_since_update', 0, ...
    'state', 'Tentative');

% 正确初始化或添加到结构体数组
if isempty(tracker.tracks)
    % 如果轨迹数组为空，初始化它
    tracker.tracks = newTrack;
else
    % 否则，添加新轨迹
    tracker.tracks(end+1) = newTrack;
end

% 更新下一个轨迹ID
tracker.nextTrackId = tracker.nextTrackId + 1;
end

%-------------------------------------------------------------------------
% 删除过期的轨迹
function tracker = deleteExpiredTracks(tracker)
toDelete = [];

for i = 1:length(tracker.tracks)
    if tracker.tracks(i).time_since_update > tracker.maxAge
        toDelete = [toDelete, i];
    end
end

% 从后向前删除，避免索引问题
for i = length(toDelete):-1:1
    tracker.tracks(toDelete(i)) = [];
end
end

%-------------------------------------------------------------------------
% 获取活跃轨迹
function activeTracks = getActiveTracks(tracker)
    activeTracks = [];
    for i = 1:length(tracker.tracks)
        % 核心逻辑：只有状态为Confirmed，且这一帧必须【被实际观测值更新过】才显示
        % 这样目标一拐弯，如果老ID没跟上，它会立刻在视觉上隐身，不会出现“滑行点”
        if strcmp(tracker.tracks(i).state, 'Confirmed') && ...
           tracker.tracks(i).time_since_update == 0  % <--- 强制要求当前帧有更新
            
            state = tracker.tracks(i).kalmanFilter.x;
            activeTracks = [activeTracks; tracker.tracks(i).id, state(1), state(2), state(3), state(4)];
        end
    end
end
%-------------------------------------------------------------------------
% 卡尔曼滤波器预测步骤
function kf = predict(kf)
% 预测状态
kf.x = kf.F * kf.x;

% 预测误差协方差
kf.P = kf.F * kf.P * kf.F' + kf.Q;
end

%-------------------------------------------------------------------------
% 卡尔曼滤波器更新步骤
function kf = update(kf, z)
% 计算卡尔曼增益
S = kf.H * kf.P * kf.H' + kf.R;
K = kf.P * kf.H' * inv(S);

% 更新状态估计
y = z - kf.H * kf.x;  % 测量残差
kf.x = kf.x + K * y;

% 更新误差协方差
I = eye(size(kf.P));
kf.P = (I - K * kf.H) * kf.P;
end

%-------------------------------------------------------------------------
% 匈牙利算法实现
function [assignment_lyb, cost] = hungarianAlgorithm(costMat)

assignment = zeros(1,size(costMat,1));
cost = 0;

validMat = costMat == costMat & costMat < Inf; %标识costMat中的有效元素（非NaN非Inf）
bigM = 10^(ceil(log10(sum(costMat(validMat))))+1);
costMat(~validMat) = bigM;

% costMat(costMat~=costMat)=Inf;
% validMat = costMat<Inf;
validCol = any(validMat,1);
validRow = any(validMat,2);

nRows = sum(validRow);
nCols = sum(validCol);
n = max(nRows,nCols);
if ~n
    return
end

maxv=10*max(costMat(validMat));

dMat = zeros(n) + maxv;
dMat(1:nRows,1:nCols) = costMat(validRow,validCol);

%*************************************************
% Munkres' Assignment Algorithm starts here
%*************************************************

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%   STEP 1: Subtract the row minimum from each row.
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
minR = min(dMat,[],2);
minC = min(bsxfun(@minus, dMat, minR));

%**************************************************************************
%   STEP 2: Find a zero of dMat. If there are no starred zeros in its
%           column or row start the zero. Repeat for each zero
%**************************************************************************
zP = dMat == bsxfun(@plus, minC, minR);

starZ = zeros(n,1);
while any(zP(:))
    [r,c]=find(zP,1);
    starZ(r)=c;
    zP(r,:)=false;
    zP(:,c)=false;
end

while 1
    %**************************************************************************
    %   STEP 3: Cover each column with a starred zero. If all the columns are
    %           covered then the matching is maximum
    %**************************************************************************
    if all(starZ>0)
        break
    end
    coverColumn = false(1,n);
    coverColumn(starZ(starZ>0))=true;
    coverRow = false(n,1);
    primeZ = zeros(n,1);
    [rIdx, cIdx] = find(dMat(~coverRow,~coverColumn)==bsxfun(@plus,minR(~coverRow),minC(~coverColumn)));
    while 1
        %**************************************************************************
        %   STEP 4: Find a noncovered zero and prime it.  If there is no starred
        %           zero in the row containing this primed zero, Go to Step 5.
        %           Otherwise, cover this row and uncover the column containing
        %           the starred zero. Continue in this manner until there are no
        %           uncovered zeros left. Save the smallest uncovered value and
        %           Go to Step 6.
        %**************************************************************************
        cR = find(~coverRow);
        cC = find(~coverColumn);
        rIdx = cR(rIdx);
        cIdx = cC(cIdx);
        Step = 6;
        while ~isempty(cIdx)
            uZr = rIdx(1);
            uZc = cIdx(1);
            primeZ(uZr) = uZc;
            stz = starZ(uZr);
            if ~stz
                Step = 5;
                break;
            end
            coverRow(uZr) = true;
            coverColumn(stz) = false;
            z = rIdx==uZr;
            rIdx(z) = [];
            cIdx(z) = [];
            cR = find(~coverRow);
            z = dMat(~coverRow,stz) == minR(~coverRow) + minC(stz);
            rIdx = [rIdx(:);cR(z)];
            cIdx = [cIdx(:);stz(ones(sum(z),1))];
        end
        if Step == 6
            % *************************************************************************
            % STEP 6: Add the minimum uncovered value to every element of each covered
            %         row, and subtract it from every element of each uncovered column.
            %         Return to Step 4 without altering any stars, primes, or covered lines.
            %**************************************************************************
            [minval,rIdx,cIdx]=outerplus(dMat(~coverRow,~coverColumn),minR(~coverRow),minC(~coverColumn));
            minC(~coverColumn) = minC(~coverColumn) + minval;
            minR(coverRow) = minR(coverRow) - minval;
        else
            break
        end
    end
    %**************************************************************************
    % STEP 5:
    %  Construct a series of alternating primed and starred zeros as
    %  follows:
    %  Let Z0 represent the uncovered primed zero found in Step 4.
    %  Let Z1 denote the starred zero in the column of Z0 (if any).
    %  Let Z2 denote the primed zero in the row of Z1 (there will always
    %  be one).  Continue until the series terminates at a primed zero
    %  that has no starred zero in its column.  Unstar each starred
    %  zero of the series, star each primed zero of the series, erase
    %  all primes and uncover every line in the matrix.  Return to Step 3.
    %**************************************************************************
    rowZ1 = find(starZ==uZc);
    starZ(uZr)=uZc;
    while rowZ1>0
        starZ(rowZ1)=0;
        uZc = primeZ(rowZ1);
        uZr = rowZ1;
        rowZ1 = find(starZ==uZc);
        starZ(uZr)=uZc;
    end
end

% Cost of assignment
rowIdx = find(validRow);
colIdx = find(validCol);
starZ = starZ(1:nRows);
vIdx = starZ <= nCols;
assignment(rowIdx(vIdx)) = colIdx(starZ(vIdx));
pass = assignment(assignment>0);
pass(~diag(validMat(assignment>0,pass))) = 0;
assignment(assignment>0) = pass;
cost = trace(costMat(assignment>0,assignment(assignment>0)));
assignment_lyb = [rowIdx(vIdx),colIdx(starZ(vIdx)).'];
end

function [minval,rIdx,cIdx]=outerplus(M,x,y)
ny=size(M,2);
minval=inf;
for c=1:ny
    M(:,c)=M(:,c)-(x+y(c));
    minval = min(minval,min(M(:,c)));
end
[rIdx,cIdx]=find(M==minval);
end



%-------------------------------------------------------------------------
% 可视化结果
function visualizeResults(detections, activeTracks, frame, ftr)

    figure(ftr); hold off;
    
    % 绘制雷达原点
    plot(0, 0, 'k.', 'MarkerSize', 5, 'LineWidth', 2);
    text(0+0.01, 0+0.01, 'Radar', 'Color', 'black', 'FontSize', 12);
    
    % 设置画板范围
    xlim([-5 5]);
    ylim([0 15]);  % 纵向深度，可以根据你的实际会议室大小改为 15 或 20
    
    % 🔴 关键修复 1：左右镜像反转
    set(gca, 'XDir', 'reverse'); 
    
    % 🔴 关键修复 2：强制锁定 1:1 真实物理比例（解决被压扁的问题）
    daspect([1 1 1]); 
    
    grid on;
    hold on;
    
    % 绘制检测点
    if ~isempty(detections)
        plot(detections(:,1), detections(:,2), 'go', 'MarkerSize', 10, 'LineWidth', 2);
    end
    
    % 绘制跟踪轨迹
    if ~isempty(activeTracks)
        for i = 1:size(activeTracks, 1)
            trackId = activeTracks(i, 1);
            x = activeTracks(i, 2);
            y = activeTracks(i, 3);
            vx = activeTracks(i, 4);
            vy = activeTracks(i, 5);
    
            % 绘制速度向量
            quiver(x, y, vx, vy, 2, 'Color', 'blue', 'LineWidth', 1.5);
            % 绘制红点
            plot(x, y, 'ro', 'MarkerSize', 12, 'LineWidth', 2);
            % 绘制轨迹ID
            text(x+0.1, y+0.2, num2str(trackId), 'Color', 'red', 'FontSize', 12, 'FontWeight', 'bold');
        end
    end
    
    % 重新确认坐标轴范围和锁定比例（防止被循环覆盖）
    xlim([-3 3]);
    ylim([-1 5]);
    set(gca, 'XDir', 'reverse');
    daspect([1 1 1]);
    
    title(sprintf('Frame %d', frame));

end