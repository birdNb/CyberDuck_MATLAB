function robot = buildPreviewRobot(urdfPath)
%BUILDPREVIEWROBOT 用低面数网格建一棵只供编辑器预览的刚体树。
% 不传参时用内置 CyberDuck。实机与孪生确认仍走原始 URDF / 原始网格。
%
% 首次会把 STL 减面写到 robot/preview（或外部 URDF 旁的缓存目录），之后直接复用。

if nargin < 1 || isempty(urdfPath)
    root = cyberduck.projectRoot();
    urdfPath = fullfile(root, 'robot', 'CyberDuck_V2.urdf');
end
urdfPath = char(urdfPath);

[previewUrdf, meshDir] = cyberduck.ensurePreviewMeshes(urdfPath);
try
    robot = importrobot(previewUrdf, 'MeshPath', meshDir);
catch
    robot = importrobot(previewUrdf);
end
robot.DataFormat = 'struct';
try, robot.Gravity = [0 0 -9.81]; catch, end
end
