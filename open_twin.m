%% 打开 Simscape Multibody 数字孪生
setup_path;
slx = fullfile(cyberduck.projectRoot, 'models', 'CyberDuck_Twin.slx');
assert(isfile(slx), '请先运行 cyberduck.importSimscapeModel');
open_system(slx);
cyberduck.wireSimscapeJoints;
