function report = validateSequence(seq, varargin)
%VALIDATESEQUENCE 检查关节位置序列是否满足孪生/实机同一契约。
%
% 契约：编辑/孪生用 actuated_joint_order；导出可用 machine_joint_order（ID 1–15）。
% 校验：关节顺序、限位、时间单调、NaN/Inf。

p = inputParser;
addParameter(p, 'strictLimits', true, @islogical);
parse(p, varargin{:});

cat = cyberduck.loadCatalog();
report = struct('ok', true, 'errors', {{}}, 'warnings', {{}});

% 契约类型：默认 CyberDuck（必须与 catalog 完全一致）；
% 'generic' 表示导入的外部机器人，只做结构校验，限位取自序列自带或跳过。
contractKind = 'cyberduck';
if isfield(seq, 'contract_kind') && ~isempty(seq.contract_kind)
    contractKind = char(seq.contract_kind);
end
isCyberDuck = strcmpi(contractKind, 'cyberduck');

if ~isfield(seq, 'joint_order') || ~isfield(seq, 't') || ~isfield(seq, 'q')
    report.ok = false;
    report.errors{end+1} = '序列缺少 joint_order / t / q 字段';
    return;
end

order = cellstr(string(seq.joint_order(:)'));
if isCyberDuck
    expectedAct = cat.actuated_joint_order;
    expectedMach = cat.machine_joint_order;
    if isequal(order, expectedAct) || isequal(order, expectedMach)
        % ok：内部顺序或本机 ID 1–15 顺序
    else
        report.ok = false;
        report.errors{end+1} = sprintf( ...
            'joint_order 须为 actuated_joint_order 或 machine_joint_order（均为 %d 路）', ...
            numel(expectedAct));
    end
end

t = seq.t(:);
Q = seq.q;
if size(Q, 1) ~= numel(t)
    report.ok = false;
    report.errors{end+1} = 'q 行数必须等于 t 长度';
    return;
end
if size(Q, 2) ~= numel(order)
    report.ok = false;
    report.errors{end+1} = 'q 列数必须等于 joint_order 长度';
    return;
end

if any(~isfinite(t)) || any(~isfinite(Q(:)))
    report.ok = false;
    report.errors{end+1} = 't 或 q 含 NaN/Inf';
end
if any(diff(t) <= 0)
    report.ok = false;
    report.errors{end+1} = '时间戳 t 必须严格递增';
end

if isCyberDuck
    limits = cat.limits_rad;
elseif isfield(seq, 'limits_rad') && isstruct(seq.limits_rad)
    limits = seq.limits_rad;
else
    limits = struct();   % 导入的机器人可能没带限位：只校验结构
end
for j = 1:numel(order)
    name = order{j};
    if ~isfield(limits, name)
        continue;
    end
    lo = limits.(name)(1);
    hi = limits.(name)(2);
    vals = Q(:, j);
    bad = vals < lo - 1e-9 | vals > hi + 1e-9;
    if any(bad)
        msg = sprintf('%s 超出限位 [%.4f, %.4f]，违规点数 %d', name, lo, hi, nnz(bad));
        if p.Results.strictLimits
            report.ok = false;
            report.errors{end+1} = msg;
        else
            report.warnings{end+1} = msg;
        end
    end
end

% 踝部在姿势序列中按位置持有；速度滑行任务另走 ankle_vel 字段
if isfield(seq, 'ankle_vel') && ~isempty(seq.ankle_vel)
    if ~isequal(size(seq.ankle_vel), [numel(t), 2])
        report.ok = false;
        report.errors{end+1} = 'ankle_vel 尺寸必须为 [N x 2] = [r_ankle, l_ankle]';
    end
end
end
