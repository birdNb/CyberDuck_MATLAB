function seq = loadSequence(filePath)
%LOADSEQUENCE 加载关节位置序列，并做契约校验。

txt = fileread(filePath);
raw = jsondecode(txt);

seq = raw;
seq.joint_order = cellstr(string(raw.joint_order(:)'));
seq.t = raw.t(:);
seq.q = raw.q;
if size(seq.q, 2) ~= numel(seq.joint_order) && size(seq.q, 1) == numel(seq.joint_order)
    seq.q = seq.q.'; % 兼容列主存储
end
if isfield(raw, 'keyframes_t')
    seq.keyframes_t = raw.keyframes_t(:);
end
if isfield(raw, 'keyframes_q')
    seq.keyframes_q = raw.keyframes_q;
end

report = cyberduck.validateSequence(seq);
if ~report.ok
    error('cyberduck:loadSequence', '序列未通过契约校验: %s', strjoin(report.errors, '; '));
end
for i = 1:numel(report.warnings)
    warning('cyberduck:loadSequence', '%s', report.warnings{i});
end
end
