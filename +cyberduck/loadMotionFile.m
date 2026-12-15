function seq = loadMotionFile(filePathOrSeq)
%LOADMOTIONFILE 读回已导出的动作，供编辑器播放和改关键帧。
%
% 支持：
%   *_joints.csv      本机 ID 列序（可带同名 *_deploy.json 里的关键帧）
%   *_deploy.json     部署 JSON
%   sequences/*.json  工程内序列
%   struct            已有 t / q（本机 ID 顺序，弧度）

if isstruct(filePathOrSeq)
    seq = filePathOrSeq;
    if ~isfield(seq, 'joint_order') || isempty(seq.joint_order)
        seq.joint_order = cyberduck.loadCatalog().machine_joint_order;
    end
    if ~isfield(seq, 'name') || isempty(seq.name)
        seq.name = 'imported_motion';
    end
    if ~isfield(seq, 'robot') || isempty(seq.robot)
        seq.robot = 'CyberDuck_V2';
    end
    seq.mode = 'pose';
    seq.unit = 'rad';
    seq.contract_kind = 'cyberduck';
    seq.joint_order_scheme = 'machine_id';
    seq.t = seq.t(:);
    if size(seq.q, 1) ~= numel(seq.t) && size(seq.q, 2) == numel(seq.t)
        seq.q = seq.q.';
    end
else
    filePath = char(filePathOrSeq);
    [folder, base, ext] = fileparts(filePath);
    ext = lower(ext);

    if strcmp(ext, '.csv')
        seq = loadJointCsv(filePath);
        side = fullfile(folder, [stripSuffix(base) '_deploy.json']);
        if isfile(side)
            seq = attachKeyframes(seq, side);
        end
    elseif strcmp(ext, '.json')
        seq = cyberduck.loadSequence(filePath);
    else
        error('cyberduck:loadMotionFile', '只支持 .csv / .json，当前是 %s', ext);
    end
end

seq = alignMachineOrder(seq);
if ~isfield(seq, 'keyframes_t') || isempty(seq.keyframes_t)
    [seq.keyframes_t, seq.keyframes_q] = reduceKeyframes(seq.t, seq.q, deg2rad(1));
end
if ~isfield(seq, 'sample_rate_hz') || isempty(seq.sample_rate_hz)
    dt = median(diff(seq.t(:)));
    if dt > 0
        seq.sample_rate_hz = round(1 / dt);
    else
        seq.sample_rate_hz = 50;
    end
end
end

function seq = loadJointCsv(filePath)
fid = fopen(filePath, 'r');
assert(fid > 0, '无法读取 %s', filePath);
cleaner = onCleanup(@() fclose(fid));
hdr = fgetl(fid);
assert(ischar(hdr), 'CSV 没有表头');
cols = strsplit(strtrim(hdr), ',');
assert(numel(cols) >= 2, 'CSV 至少需要 t_s 和 1 列关节');
data = textscan(fid, repmat('%f', 1, numel(cols)), 'Delimiter', ',', ...
    'CollectOutput', true, 'CommentStyle', '#');
assert(~isempty(data) && ~isempty(data{1}), 'CSV 没有数据行');
M = data{1};
assert(size(M, 2) == numel(cols), 'CSV 列数与表头不一致');

names = cell(1, numel(cols) - 1);
for i = 2:numel(cols)
    names{i - 1} = regexprep(strtrim(cols{i}), '^id\d+_', '');
end

[~, base] = fileparts(filePath);
seq = struct();
seq.robot = 'CyberDuck_V2';
seq.name = stripSuffix(base);
seq.mode = 'pose';
seq.unit = 'rad';
seq.contract_kind = 'cyberduck';
seq.joint_order_scheme = 'machine_id';
seq.joint_order = names;
seq.t = M(:, 1);
seq.q = M(:, 2:end);
seq.contract = 'imported from joints csv';
end

function seq = attachKeyframes(seq, jsonPath)
try
    raw = cyberduck.loadSequence(jsonPath);
catch
    return;
end
if ~isfield(raw, 'keyframes_t') || isempty(raw.keyframes_t)
    return;
end
qK = raw.keyframes_q;
ordRaw = cellstr(string(raw.joint_order(:)'));
ordSeq = cellstr(string(seq.joint_order(:)'));
if ~isequal(ordRaw, ordSeq)
    qK = cyberduck.reorderJoints(qK, ordRaw, ordSeq);
end
seq.keyframes_t = raw.keyframes_t(:);
seq.keyframes_q = qK;
if isfield(raw, 'name') && ~isempty(raw.name)
    seq.name = raw.name;
end
if isfield(raw, 'sample_rate_hz')
    seq.sample_rate_hz = raw.sample_rate_hz;
end
end

function seq = alignMachineOrder(seq)
cat = cyberduck.loadCatalog();
ord = cellstr(string(seq.joint_order(:)'));
dst = cat.machine_joint_order;
if isequal(ord, dst)
    seq.joint_order = dst;
    return;
end
if numel(ord) == numel(dst) && all(ismember(ord, dst))
    q = cyberduck.reorderJoints(seq.q, ord, dst);
    seq.q = q;
    if isfield(seq, 'keyframes_q') && ~isempty(seq.keyframes_q)
        seq.keyframes_q = cyberduck.reorderJoints(seq.keyframes_q, ord, dst);
    end
    seq.joint_order = dst;
    seq.joint_order_scheme = 'machine_id';
    return;
end
error('cyberduck:loadMotionFile', ...
    '关节列与本机 ID 1–15 对不上，无法导入到当前编辑器。');
end

function name = stripSuffix(base)
name = regexprep(base, '(_joints|_deploy)$', '', 'ignorecase');
if isempty(name)
    name = 'imported_motion';
end
end

function [tK, qK] = reduceKeyframes(t, Q, tolRad)
% 把密采样收成少量关键帧，弦误差超过 tolRad 就留一帧。
t = t(:);
n = numel(t);
if n <= 2
    tK = t;
    qK = Q;
    return;
end
idx = 1;
i = 1;
while i < n
    lastGood = i + 1;
    j = i + 1;
    while j < n
        if chordError(t, Q, i, j + 1) > tolRad
            break;
        end
        j = j + 1;
        lastGood = j;
    end
    idx(end + 1) = lastGood; %#ok<AGROW>
    i = lastGood;
end
idx = unique(idx, 'stable');
tK = t(idx);
qK = Q(idx, :);
end

function e = chordError(t, Q, i0, i1)
tt = t(i0:i1);
QQ = Q(i0:i1, :);
if numel(tt) <= 2 || tt(end) <= tt(1)
    e = 0;
    return;
end
alpha = (tt - tt(1)) / (tt(end) - tt(1));
chord = QQ(1, :) + alpha .* (QQ(end, :) - QQ(1, :));
e = max(max(abs(QQ - chord)));
end
