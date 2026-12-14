function writeJointCsv(seq, filePath)
%WRITEJOINTCSV 写出 t + 关节位置 CSV（列序与 seq.joint_order 一致）。
% 实机部署包应为 machine_joint_order：列 = ID1 … ID15。

fid = fopen(filePath, 'w');
assert(fid > 0, '无法写入 %s', filePath);
cleaner = onCleanup(@() fclose(fid));

order = cellstr(string(seq.joint_order(:)'));
% 表头：t_s, id01_<joint>, id02_<joint>, ... 便于按本机 ID 对齐
hdr = cell(1, 1 + numel(order));
hdr{1} = 't_s';
for j = 1:numel(order)
    hdr{j + 1} = sprintf('id%02d_%s', j, order{j});
end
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
