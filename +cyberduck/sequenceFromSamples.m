function seq = sequenceFromSamples(vals, asDeg)
%SEQUENCEFROMSAMPLES 把一串数字收成可播放的关节序列。
%
% 16 列且第一列递增：t_s + 本机 ID 1–15（导出 CSV 的布局，单位弧度）
% 15 列：只有关节角，时间按 0.02 秒均匀排开
% asDeg=true 且数值明显是角度时，才把关节列从度换成弧度

vals = double(vals(:)');
vals = vals(isfinite(vals));
n = numel(vals);
if n < 15
    error('cyberduck:sequenceFromSamples', '数字太少，不能组成动作。');
end

t = [];
Q = [];
if mod(n, 16) == 0
    M = reshape(vals, 16, []).';
    tTry = M(:, 1);
    if numel(tTry) >= 2 && tTry(1) >= -1e-6 && all(diff(tTry) > 1e-9)
        t = tTry;
        Q = M(:, 2:end);
    end
end
if isempty(Q)
    if mod(n, 15) ~= 0
        error('cyberduck:sequenceFromSamples', ...
            '共 %d 个数，既不是单帧 15 关节，也不是多帧轨迹。', n);
    end
    Q = reshape(vals, 15, []).';
    t = (0:size(Q, 1) - 1).' * 0.02;
end

% 导出的 CSV 是弧度。勾了「度」但数值都在 ±2π 里时，仍按弧度读
if asDeg && max(abs(Q(:))) > 2 * pi
    Q = deg2rad(Q);
end

seq = struct('t', t, 'q', Q, 'name', 'imported_motion');
seq = cyberduck.loadMotionFile(seq);
end
