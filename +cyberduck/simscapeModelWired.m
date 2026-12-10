function tf = simscapeModelWired(modelName)
%SIMSCAPEMODELWIRED 判断 Simscape 孪生模型是否已接入关节驱动数据。
%
% smimport 生成的模型默认没有任何驱动：关节 Position Target 是悬空的。
% 这种模型被 open_system 打开后不会动，看起来像"确认完成了"，其实没有回放。
% 本函数用来决定 confirmInTwin 的 auto 后端该走 Simscape 还是刚体树。
%
% 判定依据（满足其一即认为已接线）：
%   1) 模型里存在名字含 "cyberduck" 的块（手工接线的常见命名）；
%   2) 存在引用 cyberduck 变量的 From Workspace 数据源。
% 无法判定（或没有 Simulink）时返回 false —— 调用方退回刚体树动画，行为安全。

if nargin < 1 || isempty(modelName)
    modelName = 'CyberDuck_Twin';
end
tf = false;

root = cyberduck.projectRoot();
slx = fullfile(root, 'models', [modelName '.slx']);
if ~isfile(slx)
    return;
end

cleaner = '';
try
    loadedBefore = bdIsLoaded(modelName);
    if ~loadedBefore
        load_system(slx);
        cleaner = onCleanup(@() close_system(modelName, 0));
    end

    hits = find_system(modelName, 'LookUnderMasks', 'all', ...
        'FollowLinks', 'on', 'RegExp', 'on', 'Name', 'cyberduck');
    if ~isempty(hits)
        tf = true;
    else
        % From Workspace 块的变量名是否为 cyberduck_q / cyberduck_q_ts
        fromWs = find_system(modelName, 'LookUnderMasks', 'all', ...
            'FollowLinks', 'on', 'RegExp', 'on', 'ReferenceBlock', 'FromWorkspace');
        for i = 1:numel(fromWs)
            try
                vn = get_param(fromWs{i}, 'VariableName');
            catch
                vn = '';
            end
            if contains(lower(vn), 'cyberduck')
                tf = true;
                break;
            end
        end
    end
catch
    tf = false;
end

if ~isempty(cleaner)
    clear cleaner
end
end
