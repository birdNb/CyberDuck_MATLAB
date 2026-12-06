function robot = buildRigidBodyTree()
%BUILDRIGIDBODYTREE 从 URDF 构建 Robotics System Toolbox 刚体树（快速预览用）。
% Simscape Multibody 数字孪生请用 cyberduck.importSimscapeModel。

root = cyberduck.projectRoot();
urdf = fullfile(root, 'robot', 'CyberDuck_V2.urdf');
assert(isfile(urdf), '缺少 URDF: %s', urdf);
meshDir = fullfile(root, 'robot', 'meshes');

% MeshPath 保证 STL 相对路径能解析（预览空白常见原因之一）
try
    robot = importrobot(urdf, 'MeshPath', meshDir);
catch
    robot = importrobot(urdf);
end
robot.DataFormat = 'struct';
robot.Gravity = [0 0 -9.81];
end
