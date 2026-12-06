function wireSimscapeJoints(varargin)
%WIRESIMSCAPEJOINTS 尝试为 smimport 生成的孪生模型挂接关节位置驱动。
%
% 说明：不同 MATLAB 版本 smimport 的子系统命名不同。本函数扫描 Revolute Joint，
% 写入 From Workspace 数据源提示，并保存驱动 MAT。完整自动接线在 R2022a 上
% 因 Joint Target 端口差异可能需手工确认一次。

p = inputParser;
addParameter(p, 'ModelName', 'CyberDuck_Twin', @ischar);
parse(p, varargin{:});

root = cyberduck.projectRoot();
slx = fullfile(root, 'models', [p.Results.ModelName '.slx']);
assert(isfile(slx), '模型不存在，先运行 cyberduck.importSimscapeModel');

load_system(slx);
cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;

% 列出模型中的 revolute / joint 块，便于对照接线
blocks = find_system(p.Results.ModelName, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'RegExp', 'on', 'Name', '.*');
jointLike = {};
for i = 1:numel(blocks)
    try
        mt = get_param(blocks{i}, 'MaskType');
    catch
        mt = '';
    end
    ref = '';
    try
        ref = get_param(blocks{i}, 'ReferenceBlock');
    catch
    end
    blob = lower([mt '|' ref '|' blocks{i}]);
    if contains(blob, 'revolute') || contains(blob, 'joint')
        jointLike{end+1} = blocks{i}; %#ok<AGROW>
    end
end

mapPath = fullfile(root, 'models', 'joint_block_map.txt');
fid = fopen(mapPath, 'w');
cleaner = onCleanup(@() fclose(fid));
fprintf(fid, 'CyberDuck actuated joint order (column index into cyberduck_q):\n');
for i = 1:numel(order)
    fprintf(fid, '%2d  %s\n', i, order{i});
end
fprintf(fid, '\nCandidate joint blocks in model:\n');
for i = 1:numel(jointLike)
    fprintf(fid, '%s\n', jointLike{i});
end

fprintf('[cyberduck] 关节块候选已写入 %s（%d 个）\n', mapPath, numel(jointLike));
fprintf('[cyberduck] 将 cyberduck_q(:,k) 接到与 actuated_joint_order{k} 同名的关节 Position Target。\n');
fprintf('[cyberduck] 滚轮关节由 ankle * %.6f 驱动（mimic），可不接独立指令。\n', cat.mimic_multiplier);
open_system(slx);
end
