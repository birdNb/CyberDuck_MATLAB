function pathOut = saveSequence(seq, filePath)
%SAVESEQUENCE 保存关节位置序列（JSON）。孪生确认与实机执行读同一文件。

report = cyberduck.validateSequence(seq);
if ~report.ok
    error('cyberduck:saveSequence', '拒绝保存非法序列: %s', strjoin(report.errors, '; '));
end

if nargin < 2 || isempty(filePath)
    root = cyberduck.projectRoot();
    filePath = fullfile(root, 'sequences', [seq.name '.json']);
end

payload = seq;
payload.joint_order = seq.joint_order(:);
payload.t = seq.t(:);
% JSON 友好：q 按行写出
payload.q = seq.q;
if isfield(seq, 'keyframes_t')
    payload.keyframes_t = seq.keyframes_t(:);
    payload.keyframes_q = seq.keyframes_q;
end

txt = jsonencode(payload);
fid = fopen(filePath, 'w');
assert(fid > 0, '无法写入 %s', filePath);
cleaner = onCleanup(@() fclose(fid));
fwrite(fid, txt, 'char');
pathOut = filePath;
fprintf('[cyberduck] 已保存序列: %s\n', pathOut);
end
