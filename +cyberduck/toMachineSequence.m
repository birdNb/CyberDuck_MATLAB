function seqOut = toMachineSequence(seq)
%TOMACHINESEQUENCE 把序列关节列重排为本机 ID 1–15 顺序。
%
% 编辑/孪生内部仍用 actuated_joint_order；导出与实机下发用本函数结果。
% 本机约定：
%   1 右踝/右轮  2 右膝  3 右髋pitch  4 右髋roll  5 右髋yaw
%   6 左踝/左轮  7 左膝  8 左髋pitch  9 左髋roll 10 左髋yaw
%  11 头pitch   12 脖pitch 13 头yaw  14 头roll  15 嘴

cat = cyberduck.loadCatalog();
src = cellstr(string(seq.joint_order(:)'));
dst = cat.machine_joint_order;
assert(numel(dst) == 15, 'machine_joint_order 必须是 15 路');

idx = zeros(1, numel(dst));
for i = 1:numel(dst)
    j = find(strcmp(src, dst{i}), 1);
    assert(~isempty(j), '序列缺少本机关节 %s (ID %d)', dst{i}, i);
    idx(i) = j;
end

seqOut = seq;
seqOut.joint_order = dst;
seqOut.q = seq.q(:, idx);
if isfield(seq, 'keyframes_q') && ~isempty(seq.keyframes_q)
    seqOut.keyframes_q = seq.keyframes_q(:, idx);
end
seqOut.joint_order_scheme = 'machine_id';
if isfield(cat, 'machine_joint_labels')
    seqOut.machine_joint_labels = cat.machine_joint_labels(:);
end
end
