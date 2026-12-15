function deg = defaultPoseDeg(jointOrder)
%DEFAULTPOSEDEG 轮行收缩默认姿态（度），顺序与 jointOrder 一致。
%
% 模型左右髋 pitch / 膝 / 踝同向，roll / yaw 相反。
% 轮行收缩：髋约 +97°、膝约 -95°。
% 头颈用电机角：头俯仰 87.16°、脖子俯仰 83.16°、头 yaw/roll 为 0°。
% 脖子俯仰写入模型时取反（仿真轴与电机相反）。

cat = cyberduck.loadCatalog();
assert(isfield(cat, 'drive_default_deg'), 'joint_catalog 缺少 drive_default_deg');
jointOrder = cellstr(string(jointOrder(:)'));
deg = zeros(1, numel(jointOrder));
src = cat.drive_default_deg;
for i = 1:numel(jointOrder)
    name = jointOrder{i};
    if isfield(src, name)
        deg(i) = double(src.(name));
    end
end
end
