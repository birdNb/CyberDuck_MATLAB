function cfg = applyConfig(robot, qActuated, jointOrder)
%APPLYCONFIG 把关节位置写到刚体树配置。
%
%   applyConfig(robot, q)             CyberDuck 契约：catalog 顺序 + 滚轮 mimic
%   applyConfig(robot, q, jointOrder) 通用模式：按关节名直接映射，不做 mimic
%                                     （导入外部 URDF 的机器人走这条分支）
%
% 持久化目录与索引，减少滑条拖动时的开销。

if nargin >= 3 && ~isempty(jointOrder)
    orderIn = cellstr(string(jointOrder(:)'));
    catTmp = cyberduck.loadCatalog();
    % 本机 ID 顺序 / 任意排列：先重排到 actuated，再走 mimic 路径
    if numel(orderIn) == numel(catTmp.actuated_joint_order) && ...
            all(ismember(orderIn, catTmp.actuated_joint_order))
        qAct = cyberduck.reorderJoints(qActuated, orderIn, catTmp.actuated_joint_order);
        cfg = cyberduck.applyConfig(robot, qAct);
        return;
    end
    cfg = applyConfigGeneric(robot, qActuated, orderIn);
    return;
end

persistent catCache orderAll actuated idxInAll mul cfgTemplate cfgJointIdx robotKey
key = sprintf('%s_%d', robot.DataFormat, robot.NumBodies);
if isempty(catCache)
    catCache = cyberduck.loadCatalog();
    orderAll = catCache.joint_order_all;
    actuated = catCache.actuated_joint_order;
    mul = catCache.mimic_multiplier;
    idxInAll = zeros(1, numel(actuated));
    for k = 1:numel(actuated)
        idxInAll(k) = find(strcmp(orderAll, actuated{k}), 1);
    end
end
if isempty(cfgTemplate) || ~strcmp(robotKey, key)
    cfgTemplate = homeConfiguration(robot);
    cfgJointIdx = zeros(1, numel(cfgTemplate));
    for i = 1:numel(cfgTemplate)
        ii = find(strcmp(orderAll, cfgTemplate(i).JointName), 1);
        if ~isempty(ii), cfgJointIdx(i) = ii; end
    end
    robotKey = key;
end

qAct = qActuated(:).';
% 12 号脖子俯仰：仿真轴与电机相反，预览取反；表格和导出仍用电机角
iNeck = find(strcmp(actuated, 'neck_pitch_joint'), 1);
if ~isempty(iNeck)
    qAct(iNeck) = -qAct(iNeck);
end
qAll = zeros(1, numel(orderAll));
qAll(idxInAll) = qAct;

iRA = find(strcmp(actuated, 'r_ankle_joint'), 1);
iLA = find(strcmp(actuated, 'l_ankle_joint'), 1);
if ~isempty(iRA)
    for name = {'r_roller_back_joint','r_roller_front_joint'}
        ii = find(strcmp(orderAll, name{1}), 1);
        if ~isempty(ii), qAll(ii) = mul * qAct(iRA); end
    end
end
if ~isempty(iLA)
    for name = {'l_roller_back_joint','l_roller_front_joint'}
        ii = find(strcmp(orderAll, name{1}), 1);
        if ~isempty(ii), qAll(ii) = mul * qAct(iLA); end
    end
end

cfg = cfgTemplate;
for i = 1:numel(cfg)
    if cfgJointIdx(i) > 0
        cfg(i).JointPosition = qAll(cfgJointIdx(i));
    end
end
end

function cfg = applyConfigGeneric(robot, q, jointOrder)
%APPLYCONFIGGENERIC 通用模式：按关节名把 q 写进 homeConfiguration 模板。
% 不依赖 joint_catalog.json，也不展开 mimic（导入的机器人没有 mimic 表）。
% 不做跨机器人缓存：两份模型的关节点数可能恰好相同，缓存会张冠李戴。

order = cellstr(string(jointOrder(:)'));
qRow = q(:).';
kNeck = find(strcmp(order, 'neck_pitch_joint'), 1);
if ~isempty(kNeck) && kNeck <= numel(qRow)
    qRow(kNeck) = -qRow(kNeck);
end
cfg = homeConfiguration(robot);
if ~isstruct(cfg)
    error('cyberduck:applyConfig', ...
        'robot.DataFormat 必须是 ''struct''（先执行 robot.DataFormat = ''struct''）');
end
if isempty(order)
    return;
end

idx = containers.Map(order, num2cell(1:numel(order)));
for i = 1:numel(cfg)
    nm = cfg(i).JointName;
    if isempty(nm) || ~isKey(idx, nm)
        continue;
    end
    k = idx(nm);
    if k >= 1 && k <= numel(qRow)
        cfg(i).JointPosition = qRow(k);
    end
end
end
