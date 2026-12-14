function qAct = machineToActuated(qMachine, varargin)
%MACHINETOACTUATED 本机 ID 1–N 角度向量 → actuated_joint_order 行向量。
%
% qMachine: 1xK，K=14 或 15（缺嘴时保留默认）。
% Name-Value:
%   DefaultQ ([])  未给出的关节默认值；空则用 HOME

p = inputParser;
addParameter(p, 'DefaultQ', [], @(x) isnumeric(x) || isempty(x));
parse(p, varargin{:});

cat = cyberduck.loadCatalog();
orderAct = cat.actuated_joint_order;
orderMach = cat.machine_joint_order;
nAct = numel(orderAct);
nMach = numel(orderMach);

qMachine = double(qMachine(:)');
nIn = numel(qMachine);
assert(nIn >= 1 && nIn <= nMach, ...
    '本机姿态需要 1–%d 个角度（ID 顺序），当前 %d 个', nMach, nIn);

if ~isempty(p.Results.DefaultQ)
    qAct = double(p.Results.DefaultQ(:)');
    assert(numel(qAct) == nAct, 'DefaultQ 长度必须为 %d', nAct);
else
    qAct = cyberduck.qFromMap(cat.home_joint_pos, orderAct);
    qAct = qAct(:)';
end

for id = 1:nIn
    name = orderMach{id};
    j = find(strcmp(orderAct, name), 1);
    assert(~isempty(j), 'catalog 缺少关节 %s', name);
    qAct(j) = qMachine(id);
end
end
