function qOut = reorderJoints(qIn, orderIn, orderOut)
%REORDERJOINTS 按关节名把 q 的列从 orderIn 重排到 orderOut。

orderIn = cellstr(string(orderIn(:)'));
orderOut = cellstr(string(orderOut(:)'));
Q = double(qIn);
if isvector(Q)
    rowVec = size(Q, 1) == 1 || numel(Q) == numel(orderIn);
    Q = Q(:).';
    assert(numel(Q) == numel(orderIn), 'q 长度与 orderIn 不一致');
    qOut = zeros(1, numel(orderOut));
    for i = 1:numel(orderOut)
        j = find(strcmp(orderIn, orderOut{i}), 1);
        assert(~isempty(j), '缺少关节 %s', orderOut{i});
        qOut(i) = Q(j);
    end
    if ~rowVec
        qOut = qOut(:);
    end
    return;
end

assert(size(Q, 2) == numel(orderIn), 'q 列数与 orderIn 不一致');
idx = zeros(1, numel(orderOut));
for i = 1:numel(orderOut)
    j = find(strcmp(orderIn, orderOut{i}), 1);
    assert(~isempty(j), '缺少关节 %s', orderOut{i});
    idx(i) = j;
end
qOut = Q(:, idx);
end
