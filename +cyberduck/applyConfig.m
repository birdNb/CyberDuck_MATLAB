function cfg = applyConfig(robot, qActuated)
%APPLYCONFIG 把 15 路主动关节位置写到刚体树配置（含滚轮 mimic）。
% 持久化目录与索引，减少滑条拖动时的开销。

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
