function previewPose(qOrMap, varargin)
%PREVIEWPOSE 用刚体树显示单帧关节位置（编辑时即时确认姿态）。

p = inputParser;
addParameter(p, 'Title', 'CyberDuck pose', @ischar);
addParameter(p, 'NewFigure', true, @islogical);
parse(p, varargin{:});

cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;
if isnumeric(qOrMap)
    q = qOrMap(:).';
else
    q = cyberduck.qFromMap(qOrMap, order);
end
assert(numel(q) == numel(order), '需要 %d 路主动关节位置', numel(order));

robot = cyberduck.buildRigidBodyTree();
cfg = cyberduck.applyConfig(robot, q);

if p.Results.NewFigure
    figure('Name', p.Results.Title, 'Color', 'w');
end
show(robot, cfg, 'Frames', 'off', 'PreservePlot', false);
title(p.Results.Title, 'Interpreter', 'none');
view(135, 20);
axis equal;
end
