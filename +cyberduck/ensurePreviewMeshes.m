function [previewUrdf, meshDir] = ensurePreviewMeshes(urdfPath)
%ENSUREPREVIEWMESHES 为 URDF 准备减面后的 STL，并写出只改了网格路径的预览 URDF。
% 目标大约每个零件不超过 2500 面，小零件保持原样。源文件更新后会重新生成。

urdfPath = char(urdfPath);
[urdfDir, urdfName] = fileparts(urdfPath);
root = cyberduck.projectRoot();
builtin = strcmpi(urdfPath, fullfile(root, 'robot', 'CyberDuck_V2.urdf'));
if builtin
    meshDir = fullfile(root, 'robot', 'preview');
else
    meshDir = fullfile(root, 'robot', 'preview_cache', matlab.lang.makeValidName(urdfName));
end
if ~isfolder(meshDir)
    mkdir(meshDir);
end
previewUrdf = fullfile(meshDir, [urdfName '_preview.urdf']);

txt = fileread(urdfPath);
% 只改 mesh 路径，关节和惯性不动
pat = 'filename\s*=\s*"([^"]+)"';
toks = regexp(txt, pat, 'tokens');
meshes = {};
if ~isempty(toks)
    for i = 1:numel(toks)
        meshes{end+1} = toks{i}{1}; %#ok<AGROW>
    end
    meshes = unique(meshes, 'stable');
    [~, ord] = sort(cellfun(@numel, meshes), 'descend');
    meshes = meshes(ord);
end

for i = 1:numel(meshes)
    rel = meshes{i};
    src = locateMesh(urdfDir, rel);
    [~, base, ext] = fileparts(rel);
    if isempty(ext), ext = '.stl'; end
    destName = [base ext];
    dest = fullfile(meshDir, destName);
    if isempty(src) || ~isfile(src)
        continue;
    end
    if isfile(dest)
        ds = dir(src); dd = dir(dest);
        if dd.datenum >= ds.datenum && dd.bytes > 0
            continue;
        end
    end
    reduceOne(src, dest);
end

out = txt;
for i = 1:numel(meshes)
    rel = meshes{i};
    [~, base, ext] = fileparts(rel);
    if isempty(ext), ext = '.stl'; end
    % 预览 URDF 与减面 STL 放在同一目录，文件名不再带子目录
    out = strrep(out, rel, [base ext]);
end
fid = fopen(previewUrdf, 'w');
assert(fid > 0, '写不了预览 URDF: %s', previewUrdf);
fwrite(fid, out);
fclose(fid);
end

function src = locateMesh(urdfDir, rel)
src = '';
cands = { fullfile(urdfDir, rel), ...
          fullfile(urdfDir, 'meshes', rel), ...
          fullfile(fileparts(urdfDir), rel) };
[~, base, ext] = fileparts(rel);
cands{end+1} = fullfile(urdfDir, 'meshes', [base ext]); %#ok<AGROW>
for i = 1:numel(cands)
    if isfile(cands{i})
        src = cands{i};
        return;
    end
end
end

function reduceOne(src, dest)
try
    tr = stlread(src);
    faces = tr.ConnectivityList;
    verts = tr.Points;
catch
    copyfile(src, dest);
    return;
end
nF = size(faces, 1);
if nF < 3
    copyfile(src, dest);
    return;
end
% 预览够看即可：大零件压到约 2500 面，很小的零件不动
target = max(80, min(2500, round(0.16 * nF)));
if nF <= target + 40
    copyfile(src, dest);
    return;
end
try
    fv = reducepatch(faces, verts, target);
    if ~isfield(fv, 'faces') || size(fv.faces, 1) < 3
        copyfile(src, dest);
        return;
    end
    trOut = triangulation(fv.faces, fv.vertices);
    stlwrite(trOut, dest);
catch
    copyfile(src, dest);
end
end
