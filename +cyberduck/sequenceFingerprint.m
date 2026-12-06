function fp = sequenceFingerprint(seq)
%SEQUENCEFINGERPRINT 对 joint_order + t + q 做稳定哈希，保证确认/执行同一套数据。
order = strjoin(cellstr(string(seq.joint_order(:)')), ',');
raw = sprintf('%s|%s|%s', order, sprintf('%.9g,', seq.t(:)), sprintf('%.9g,', seq.q(:)));

% 使用稳定的字节累加哈希（避免 uint64 溢出在部分 MATLAB 版本表现不一致）
bytes = double(uint8(raw));
h1 = 2166136261;
h2 = 0;
for i = 1:numel(bytes)
    h1 = mod(bitxor(h1, bytes(i)) * 16777619, 2^32);
    h2 = mod(h2 * 33 + bytes(i), 2^32);
end
fp = sprintf('%08x%08x', h1, h2);
end
