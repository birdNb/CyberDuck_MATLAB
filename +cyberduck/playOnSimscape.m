function playOnSimscape(seq, varargin)
%PLAYONSIMSCAPE 把同一套关节位置灌进 Simscape Multibody 模型回放。
%
% 约定: 工作区变量 cyberduck_q_ts 为 timeseries / timetable，
% 模型中各 Revolute Joint 的目标位置由 From Workspace / 输入端口读取。
% 若模型尚未接线，本函数会生成驱动数据并打开模型，提示手工完成首次接线。

p = inputParser;
addParameter(p, 'PlaybackSpeed', 1.0, @isnumeric); %#ok<NASGU>
parse(p, varargin{:});

root = cyberduck.projectRoot();
slx = fullfile(root, 'models', 'CyberDuck_Twin.slx');
assert(isfile(slx), '请先运行 cyberduck.importSimscapeModel');

% 导出驱动时间序列到工作区（确认=执行同一 q）
assignin('base', 'cyberduck_seq_name', seq.name);
assignin('base', 'cyberduck_joint_order', seq.joint_order);
assignin('base', 'cyberduck_t', seq.t(:));
assignin('base', 'cyberduck_q', seq.q);
assignin('base', 'cyberduck_fingerprint', cyberduck.sequenceFingerprint(seq));

% timeseries 结构: 每列一个关节
ts = timeseries(seq.q, seq.t(:), 'Name', 'cyberduck_q_ts');
ts.DataInfo.Units = 'rad';
assignin('base', 'cyberduck_q_ts', ts);

% 也写 MAT，供模型 From File 使用
matPath = fullfile(root, 'models', 'cyberduck_joint_drive.mat');
t = seq.t(:); %#ok<NASGU>
q = seq.q; %#ok<NASGU>
joint_order = seq.joint_order; %#ok<NASGU>
fingerprint = cyberduck.sequenceFingerprint(seq); %#ok<NASGU>
save(matPath, 't', 'q', 'joint_order', 'fingerprint');

open_system(slx);
fprintf('[cyberduck] 已加载关节驱动数据到 base 工作区与 %s\n', matPath);
if ~cyberduck.simscapeModelWired('CyberDuck_Twin')
    warning('cyberduck:playOnSimscape:notWired', ...
        ['模型里没找到 cyberduck_q 驱动接线，本次只灌数据、不会产生动画。\n' ...
         '  请按 %s 把各关节 Position Target 接到 cyberduck_q(:,i)，再 Simulation -> Run；\n' ...
         '  只想看动作对不对，用 cyberduck.confirmInTwin(...,''Backend'',''rbt'')。'], ...
        fullfile(root, 'models', 'joint_block_map.txt'));
end
fprintf('[cyberduck] 请在 Simscape 模型中将各关节 Position Target / 输入接到 cyberduck_q(:,i)。\n');
fprintf('[cyberduck] 首次接线完成后即可 Simulation -> Run 做孪生确认。\n');
end
