function setup_path()
%SETUP_PATH 把 CyberDuck_MATLAB 加入 MATLAB 路径。
root = fileparts(mfilename('fullpath'));
addpath(root);
addpath(fullfile(root, 'apps'));
% +cyberduck 包目录的父路径已通过 addpath(root) 可见
fprintf('[cyberduck] path ready: %s\n', root);
fprintf('下一步:\n');
fprintf('  1) cyberduck.createDemoMotions\n');
fprintf('  2) cyberduck.importSimscapeModel   %% 需要 Simscape Multibody\n');
fprintf('  3) CyberDuckMotionEditor           %% 动作编辑器 GUI\n');
fprintf('  4) cyberduck.confirmInTwin(''sequences/nod_hello.json'')\n');
fprintf('  5) cyberduck.executeOnRobot(''sequences/nod_hello.json'')\n');
end
