%% CyberDuck 数字孪生：编辑 → 确认 → 执行（同一套关节位置）
% 在 MATLAB 中运行本脚本，或逐段执行。

clear; clc;
setup_path;

%% 1. 生成示例动作
cyberduck.createDemoMotions;

%% 2. 预览单姿态（HOME）
cat = cyberduck.loadCatalog;
qHome = cyberduck.qFromMap(cat.home_joint_pos, cat.actuated_joint_order);
cyberduck.previewPose(qHome, 'Title', 'HOME');

%% 3. 孪生确认（刚体树回放；有 Simscape 模型时自动优先）
seqPath = fullfile(cyberduck.projectRoot, 'sequences', 'nod_hello.json');
cyberduck.confirmInTwin(seqPath, 'Backend', 'rbt', 'PlaybackSpeed', 1.0);

%% 4. 导出实机部署包（DryRun：不写串口）
fp = cyberduck.sequenceFingerprint(cyberduck.loadSequence(seqPath));
result = cyberduck.executeOnRobot(seqPath, 'DryRun', true, 'RequireFingerprint', fp);
disp(result);

%% 5. （可选）导入 Simscape Multibody 孪生
% cyberduck.importSimscapeModel;

%% 6. （可选）打开 GUI 编辑器
% CyberDuckMotionEditor;
