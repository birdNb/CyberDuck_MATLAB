function qAll = expandMimic(qActuated, jointOrderActuated)
%EXPANDMIMIC 把 15 路主动关节扩成含滚轮 mimic 的全关节向量。
% q_roller = 1.210526 * q_ankle（与 MJCF equality 一致）。

cat = cyberduck.loadCatalog();
if nargin < 2 || isempty(jointOrderActuated)
    jointOrderActuated = cat.actuated_joint_order;
end
orderAll = cat.joint_order_all;
nT = size(qActuated, 1);
qAll = zeros(nT, numel(orderAll));
mul = cat.mimic_multiplier;

idxMap = containers.Map(jointOrderActuated, num2cell(1:numel(jointOrderActuated)));
for i = 1:numel(orderAll)
    name = orderAll{i};
    if isKey(idxMap, name)
        qAll(:, i) = qActuated(:, idxMap(name));
    elseif strcmp(name, 'r_roller_back_joint') || strcmp(name, 'r_roller_front_joint')
        qAll(:, i) = mul * qActuated(:, idxMap('r_ankle_joint'));
    elseif strcmp(name, 'l_roller_back_joint') || strcmp(name, 'l_roller_front_joint')
        qAll(:, i) = mul * qActuated(:, idxMap('l_ankle_joint'));
    end
end
end
