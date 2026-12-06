function writeJointCsv(seq, filePath)
%WRITEJOINTCSV 写出 t + 15 路关节位置 CSV，固件/SDK 可直接回放。

fid = fopen(filePath, 'w');
assert(fid > 0, '无法写入 %s', filePath);
cleaner = onCleanup(@() fclose(fid));

hdr = [{'t_s'}, seq.joint_order];
fprintf(fid, '%s\n', strjoin(hdr, ','));
for k = 1:numel(seq.t)
    row = [seq.t(k), seq.q(k, :)];
    fprintf(fid, '%.9g', row(1));
    for j = 2:numel(row)
        fprintf(fid, ',%.9g', row(j));
    end
    fprintf(fid, '\n');
end
end
