function confirmInTwin(seqOrPath, varargin)
%CONFIRMINTWIN 用与实机相同的关节位置序列在孪生中回放确认。
%
% 优先: Simscape Multibody 模型 models/CyberDuck_Twin.slx（若已 import）
% 回退: Robotics System Toolbox 刚体树动画（无需 Simulink 打开）
%
% 结论口径：孪生里通过的动作，原样上实机——本函数不改写 q。

p = inputParser;
addParameter(p, 'Backend', 'auto', @(s) any(strcmp(s, {'auto','rbt','simscape'})));
addParameter(p, 'PlaybackSpeed', 1.0, @isnumeric);
parse(p, varargin{:});

if ischar(seqOrPath) || isstring(seqOrPath)
    seq = cyberduck.loadSequence(char(seqOrPath));
else
    seq = seqOrPath;
    report = cyberduck.validateSequence(seq);
    assert(report.ok, strjoin(report.errors, '; '));
end

% 契约指纹：确认阶段使用的 q 哈希，执行阶段应一致
fingerprint = cyberduck.sequenceFingerprint(seq);
fprintf('[cyberduck] 确认序列 "%s"  fingerprint=%s\n', seq.name, fingerprint);
fprintf('[cyberduck] 关节数=%d  帧数=%d  时长=%.2fs\n', ...
    numel(seq.joint_order), numel(seq.t), seq.t(end) - seq.t(1));

backend = p.Results.Backend;
if strcmp(backend, 'auto')
    root = cyberduck.projectRoot();
    slx = fullfile(root, 'models', 'CyberDuck_Twin.slx');
    if isfile(slx) && exist('smimport', 'file') == 2
        backend = 'simscape';
    else
        backend = 'rbt';
    end
end

switch backend
    case 'rbt'
        cyberduck.playOnRigidBodyTree(seq, 'PlaybackSpeed', p.Results.PlaybackSpeed);
    case 'simscape'
        cyberduck.playOnSimscape(seq, 'PlaybackSpeed', p.Results.PlaybackSpeed);
end

fprintf('[cyberduck] 孪生确认完成。若动作可接受，调用 cyberduck.executeOnRobot 原样下发。\n');
fprintf('[cyberduck] 执行时请核对手印: %s\n', fingerprint);
end
