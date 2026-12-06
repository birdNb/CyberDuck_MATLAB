function modelName = importSimscapeModel(varargin)
%IMPORTSIMSCAPEMODEL 用 smimport 从 URDF 生成 Simscape Multibody 孪生模型。
%
% 需要: Simscape Multibody
% 产物: models/CyberDuck_Twin.slx
%
% Name-Value:
%   ModelName ('CyberDuck_Twin')
%   Overwrite (true)

p = inputParser;
addParameter(p, 'ModelName', 'CyberDuck_Twin', @ischar);
addParameter(p, 'Overwrite', true, @islogical);
parse(p, varargin{:});

assert(license('test', 'Simscape_Multibody') == 1 || exist('smimport', 'file') == 2, ...
    '需要安装 Simscape Multibody');

root = cyberduck.projectRoot();
urdf = fullfile(root, 'robot', 'CyberDuck_V2.urdf');
assert(isfile(urdf), '缺少 URDF: %s', urdf);

modelsDir = fullfile(root, 'models');
if ~isfolder(modelsDir)
    mkdir(modelsDir);
end

modelName = p.Results.ModelName;
slxPath = fullfile(modelsDir, [modelName '.slx']);
if isfile(slxPath) && ~p.Results.Overwrite
    fprintf('[cyberduck] 已存在模型，跳过导入: %s\n', slxPath);
    return;
end

% smimport 在当前目录生成辅助文件，切到 models/
old = cd(modelsDir);
cleaner = onCleanup(@() cd(old));

% R2022a smimport 语法
try
    smimport(urdf, 'ModelName', modelName);
catch
    % 旧调用形式兼容
    smimport(urdf);
    if ~bdIsLoaded(modelName) && bdIsLoaded('CyberDuck_V2')
        modelName = 'CyberDuck_V2';
    end
end

if bdIsLoaded(modelName)
    save_system(modelName, slxPath);
    fprintf('[cyberduck] Simscape 孪生已生成: %s\n', slxPath);
else
    warning('cyberduck:importSimscapeModel', ...
        'smimport 已执行，请在 Simulink 中检查并另存为 %s', slxPath);
end
end
