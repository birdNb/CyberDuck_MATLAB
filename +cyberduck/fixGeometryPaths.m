function n = fixGeometryPaths(varargin)
%FIXGEOMETRYPATHS 把 Simscape File Solid 的 STL 路径改到 robot/meshes。
p = inputParser;
addParameter(p, 'ModelName', 'CyberDuck_Twin', @ischar);
parse(p, varargin{:});

root = cyberduck.projectRoot();
meshDir = fullfile(root, 'robot', 'meshes');
assert(isfolder(meshDir), '缺少网格目录: %s', meshDir);

slx = fullfile(root, 'models', [p.Results.ModelName '.slx']);
assert(isfile(slx), '缺少模型: %s', slx);
load_system(slx);

blks = find_system(p.Results.ModelName, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'MaskType', 'File Solid');
n = 0;
for i = 1:numel(blks)
    try
        old = get_param(blks{i}, 'ExtGeomFileName');
    catch
        continue;
    end
    [~, name, ext] = fileparts(old);
    if isempty(ext)
        continue;
    end
    newPath = fullfile(meshDir, [name ext]);
    if ~isfile(newPath)
        warning('cyberduck:fixGeometryPaths', '网格不存在: %s', newPath);
        continue;
    end
    set_param(blks{i}, 'ExtGeomFileName', newPath);
    n = n + 1;
end

save_system(p.Results.ModelName);
fprintf('[cyberduck] 已修复 %d 个 File Solid 路径 → %s\n', n, meshDir);
end
