function seq = makeSequence(keyframes, varargin)
%MAKESEQUENCE 由关键帧生成可孪生确认、可实机下发的关节位置序列。
%
% keyframes: struct array，字段
%   .t     秒
%   .q     1x15 或 containers.Map/struct（actuated joints，rad）
%
% Name-Value:
%   SampleRateHz (50)  插值采样率；FramesPerSpan>0 时不使用
%   FramesPerSpan (0)  每个关键帧间隔均匀采样的帧数（不含下一关键帧）
%   Method ('pchip')   插值方法；FramesPerSpan>0 时编辑器会传 linear
%   Name ('untitled')
%   Mode ('pose')      'pose' | 'skate'（skate 时另需 ankle_vel 关键帧）
%   JointOrder ({})    非空则走"通用契约"：按给定关节名（导入的 URDF），
%                      不再要求与 CyberDuck 的 actuated_joint_order 一致
%   Limits (struct())  通用契约下的关节限位 name->[lo hi]（rad）
%   RobotName ('')     通用契约下写进 seq.robot 的机器人名

p = inputParser;
addParameter(p, 'SampleRateHz', 50, @(x) isnumeric(x) && x > 0);
addParameter(p, 'FramesPerSpan', 0, @(x) isnumeric(x) && x >= 0);
addParameter(p, 'Method', 'pchip', @ischar);
addParameter(p, 'Name', 'untitled', @ischar);
addParameter(p, 'Mode', 'pose', @ischar);
addParameter(p, 'JointOrder', {}, @(x) iscell(x) || ischar(x) || isstring(x));
addParameter(p, 'Limits', struct(), @isstruct);
addParameter(p, 'RobotName', '', @ischar);
parse(p, varargin{:});

cat = cyberduck.loadCatalog();
if ~isempty(p.Results.JointOrder)
    order = cellstr(string(p.Results.JointOrder(:)'));
    if isequal(order, cat.actuated_joint_order) || isequal(order, cat.machine_joint_order)
        contractKind = 'cyberduck';
    else
        contractKind = 'generic';
    end
else
    % 默认按本机 ID 1–15 生成（与编辑器表格一致）
    order = cat.machine_joint_order;
    contractKind = 'cyberduck';
end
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

nPer = round(p.Results.FramesPerSpan);
if nPer >= 2 && nK >= 2
    % 每一段（两个关键帧之间）均匀取 nPer 帧，下一段起点不重复
    t = zeros((nK - 1) * nPer + 1, 1);
    for i = 1:nK-1
        seg = linspace(tK(i), tK(i+1), nPer + 1).';
        i0 = (i - 1) * nPer + 1;
        t(i0:i0+nPer-1) = seg(1:nPer);
    end
    t(end) = tK(end);
    dt = median(diff(t));
    fs = 1 / dt;
    method = 'linear';
else
    fs = p.Results.SampleRateHz;
    t = (tK(1):1/fs:tK(end)).';
    if t(end) < tK(end)
        t(end+1, 1) = tK(end); %#ok<AGROW>
    end
    method = p.Results.Method;
end
q = zeros(numel(t), nJ);
for j = 1:nJ
    q(:, j) = interp1(tK, qK(:, j), t, method);
end

seq = struct();
if ~isempty(p.Results.RobotName)
    seq.robot = p.Results.RobotName;
elseif strcmp(contractKind, 'cyberduck')
    seq.robot = 'CyberDuck_V2';
else
    seq.robot = 'imported_robot';
end
seq.name = p.Results.Name;
seq.mode = p.Results.Mode;
seq.unit = 'rad';
seq.contract_kind = contractKind;
seq.sample_rate_hz = fs;
seq.joint_order = order;
if strcmp(contractKind, 'cyberduck') && isequal(order, cat.machine_joint_order)
    seq.joint_order_scheme = 'machine_id';
    if isfield(cat, 'machine_joint_labels')
        seq.machine_joint_labels = cat.machine_joint_labels(:);
    end
end
seq.t = t;
seq.q = q;
seq.keyframes_t = tK;
seq.keyframes_q = qK;
seq.contract = 'edit/confirm/execute share identical joint positions';
if strcmp(contractKind, 'generic')
    seq.limits_rad = p.Results.Limits;   % 通用契约自带限位，供后续校验
end
seq.created_utc = char(datetime('now', 'TimeZone', 'UTC', 'Format', 'yyyy-MM-dd''T''HH:mm:ss''Z'''));

report = cyberduck.validateSequence(seq);
if ~report.ok
    error('cyberduck:makeSequence', strjoin(report.errors, '; '));
end
end
