function [iqData_R0,iqData_R2] = parse_IQ_data(filePath)
% 读取文本文件内容
content = fileread(filePath);
lines = splitlines(content); % 更推荐的跨平台方式

% 正则表达式模式匹配
pattern = 'F(\d+) R(\d+) T(\d+) DL(\d+)\s+([-\d\s]+)';
iqData_R0 = [];
iqData_R2 = [];
n0 = 0;
n2 = 0;

for i = 1:length(lines)
    line = lines{i};
    % 跳过空行和无效行
    if isempty(line) || ~contains(line, 'F')
        continue;
    end

    % 正则表达式匹配
    match = regexp(line, pattern, 'tokens', 'once');
    if isempty(match)
        warning(['无效行: ', line]);
        continue;
    end

    % 提取参数
    frameNum = str2double(match{1});
    rAntenna = str2double(match{2});
    tAntenna = str2double(match{3});
    dataLength = str2double(match{4});
    dataStr = match{5};

    % 解析数据序列
    data = str2double(split(dataStr, ' '));
    data = data(~isnan(data)); % 去除可能的NaN值

    % 验证数据长度
    if length(data) ~= dataLength
        error(['数据长度不匹配 - 帧', num2str(frameNum),
            ': 预期', num2str(2*dataLength), '个值，实际', num2str(length(data))]);
        return;
    end

    % 拆分I和Q分量
    I = data(1:2:end);
    Q = data(2:2:end);

    % 存储数据结构
    switch rAntenna
        case 0
            n0 = n0 + 1;
            iqData_R0{n0} = struct('frame', frameNum,...
                'receiver', rAntenna,...
                'transmitter', tAntenna,...
                'length', dataLength,...
                'I', I,...
                'Q', Q);
        case 2
            n2 = n2 + 1;
            iqData_R2{n2} = struct('frame', frameNum,...
                'receiver', rAntenna,...
                'transmitter', tAntenna,...
                'length', dataLength,...
                'I', I,...
                'Q', Q);
    end


end

% disp('数据解析完成');
% disp(['总解析帧数: ', num2str(n)]);
end