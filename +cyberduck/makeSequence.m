function seq = makeSequence(keyframes, varargin)
%MAKESEQUENCE 由关键帧生成可孪生确认、可实机下发的关节位置序列。
%
% keyframes: struct array，字段
%   .t     秒
%   .q     1x15 或 containers.Map/struct（actuated joints，rad）
%
% Name-Value:
%   SampleRateHz (50)  插值采样率
%   Method ('pchip')   插值方法
%   Name ('untitled')
%   Mode ('pose')      'pose' | 'skate'（skate 时另需 ankle_vel 关键帧）

p = inputParser;
addParameter(p, 'SampleRateHz', 50, @(x) isnumeric(x) && x > 0);
addParameter(p, 'Method', 'pchip', @ischar);
addParameter(p, 'Name', 'untitled', @ischar);
addParameter(p, 'Mode', 'pose', @ischar);
parse(p, varargin{:});

cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;
nJ = numel(order);

nK = numel(keyframes);
tK = zeros(nK, 1);
qK = zeros(nK, nJ);
for i = 1:nK
    tK(i) = keyframes(i).t;
    qi = keyframes(i).q;
    if isnumeric(qi)
        assert(numel(qi) == nJ, '关键帧 q 长度必须为 %d', nJ);
        qK(i, :) = qi(:).';
    else
        qK(i, :) = cyberduck.qFromMap(qi, order);
    end
end

[tK, ia] = sort(tK);
qK = qK(ia, :);
if any(diff(tK) <= 0)
    error('cyberduck:makeSequence', '关键帧时间必须唯一且递增');
end

fs = p.Results.SampleRateHz;
t = (tK(1):1/fs:tK(end)).';
if t(end) < tK(end)
    t(end+1, 1) = tK(end); %#ok<AGROW>
end
q = zeros(numel(t), nJ);
for j = 1:nJ
    q(:, j) = interp1(tK, qK(:, j), t, p.Results.Method);
end

seq = struct();
seq.robot = 'CyberDuck_V2';
seq.name = p.Results.Name;
seq.mode = p.Results.Mode;
seq.unit = 'rad';
seq.sample_rate_hz = fs;
seq.joint_order = order;
seq.t = t;
seq.q = q;
seq.keyframes_t = tK;
seq.keyframes_q = qK;
seq.contract = 'edit/confirm/execute share identical joint positions';
seq.created_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));

report = cyberduck.validateSequence(seq);
if ~report.ok
    error('cyberduck:makeSequence', strjoin(report.errors, '; '));
end
end
