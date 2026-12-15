function [y, threshold] = detectorOS(x,alpha)

x = x/max(x);
%% 参数设置
N = length(x);                  % 信号长度
num_guard = 8;             % 保护单元数(单边)
num_train = 12;            % 训练单元数(单边)
rank = round(0.7 * num_train); % OS-CFAR排序统计量阶数

y = false(1, N); % 输出结果
threshold = zeros(1, N); % 阈值

%% 计算所需扩展长度
extend_len = num_guard + num_train; % 单边需要扩展的长度

%% 扩展数据序列
extended_x = [x(end-extend_len+1:end); x; x(1:extend_len)];
offset = extend_len; % 扩展后原始数据的起始位置偏移量
extended_length = length(extended_x); % 扩展数组的长度

%% 处理所有点（使用扩展后的数据）
for i = 15:N
    % 计算在扩展序列中的当前位置
    pos = i + offset;
    
    % 提取左侧训练单元
    left_start = pos - num_guard - num_train;
    left_end = pos - num_guard - 1;
    left_cells = extended_x(left_start:left_end);
    
    % 提取右侧训练单元
    right_start = pos + num_guard + 1;
    right_end = pos + num_guard + num_train;
    right_cells = extended_x(right_start:right_end);
    
    % 合并训练单元
    train_cells = [left_cells; right_cells];
    
    % 排序训练单元
    sorted_cells = sort(train_cells);
    
    % 选择第k个值作为参考
    reference_level = sorted_cells(rank);
    
    % 计算阈值
    threshold(i) = alpha * reference_level;
    
    % 检测决策
    if extended_x(pos) > threshold(i) && extended_x(pos) > extended_x(pos-1) && extended_x(pos) > extended_x(pos+1)
        y(i) = true; % 目标存在
%         detectedSig = [detectedSig, x(i)];        
    end
end

end