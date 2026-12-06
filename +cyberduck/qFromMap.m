function q = qFromMap(jointMap, jointOrder)
%QFROMMAP 按约定关节顺序，从 name->value map 取出行向量。
n = numel(jointOrder);
q = zeros(1, n);
if isstruct(jointMap)
    for i = 1:n
        name = jointOrder{i};
        if isfield(jointMap, name)
            q(i) = jointMap.(name);
        end
    end
elseif isa(jointMap, 'containers.Map')
    for i = 1:n
        name = jointOrder{i};
        if isKey(jointMap, name)
            q(i) = jointMap(name);
        end
    end
else
    error('cyberduck:qFromMap', 'jointMap must be struct or containers.Map');
end
end
