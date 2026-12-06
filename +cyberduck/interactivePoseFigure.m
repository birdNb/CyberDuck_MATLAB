function ax = interactivePoseFigure(qOrMap, varargin)
%INTERACTIVEPOSEFIGURE 可旋转、可点击选关节的经典三维预览。
%
% R2022a 的 show(rigidBodyTree) 只支持经典 axes，故用独立交互窗口，
% 并在各主动关节处放可点击标记。
%
% Name-Value:
%   Title ('')              标题
%   SelectedJoint (0)       高亮的关节索引（1..n），0=无
%   JointClickFcn ([])      @(jointIndex, jointName) 点击关节回调
%   FigureName (...)        窗口名

p = inputParser;
addParameter(p, 'Title', '', @ischar);
addParameter(p, 'SelectedJoint', 0, @isnumeric);
addParameter(p, 'JointClickFcn', [], @(f) isempty(f) || isa(f, 'function_handle'));
addParameter(p, 'FigureName', 'CyberDuck 交互预览', @ischar);
parse(p, varargin{:});

persistent robotObj

cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;
nJ = numel(order);
if isnumeric(qOrMap)
    q = qOrMap(:).';
else
    q = cyberduck.qFromMap(qOrMap, order);
end

if isempty(robotObj) || ~isvalid(robotObj)
    robotObj = cyberduck.buildRigidBodyTree();
end
cfg = cyberduck.applyConfig(robotObj, q);

fig = findobj('Type', 'figure', 'Name', p.Results.FigureName);
if isempty(fig) || ~isvalid(fig)
    fig = figure('Name', p.Results.FigureName, 'Color', 'w', ...
        'NumberTitle', 'off', 'MenuBar', 'figure', 'ToolBar', 'figure', ...
        'Position', [80 160 620 520]);
    ax = axes('Parent', fig);
else
    fig = fig(1);
    ax = findobj(fig, 'Type', 'axes');
    if isempty(ax)
        ax = axes('Parent', fig);
    else
        ax = ax(1);
    end
end

% 记住视角，刷新时不跳变
hadView = isfield(ax.UserData, 'View') && ~isempty(ax.UserData.View);
if hadView
    oldView = ax.UserData.View;
else
    oldView = [135 20];
end

cla(ax);
show(robotObj, cfg, 'Parent', ax, 'Frames', 'off', ...
    'Visuals', 'on', 'PreservePlot', false);
view(ax, oldView(1), oldView(2));
axis(ax, 'equal');
grid(ax, 'on');
hold(ax, 'on');

% 关节点击球：按 FK 画在对应 link 原点
clickFcn = p.Results.JointClickFcn;
sel = p.Results.SelectedJoint;
markers = gobjects(nJ, 1);
for j = 1:nJ
    linkName = regexprep(order{j}, '_joint$', '_link');
    try
        T = getTransform(robotObj, cfg, linkName);
    catch
        continue;
    end
    pt = T(1:3, 4).';
    isSel = (j == sel);
    markers(j) = plot3(ax, pt(1), pt(2), pt(3), ...
        'o', 'MarkerSize', ternary(isSel, 14, 10), ...
        'MarkerFaceColor', ternary(isSel, [1 0.25 0.2], [0.2 0.55 1]), ...
        'MarkerEdgeColor', 'k', 'LineWidth', 1.0, ...
        'PickableParts', 'all', 'HitTest', 'on', ...
        'Tag', sprintf('joint_marker_%d', j));
    jj = j;
    jname = order{j};
    markers(j).ButtonDownFcn = @(~,~) localJointClick(jj, jname, clickFcn);
end
hold(ax, 'off');

ttl = p.Results.Title;
if isempty(ttl)
    ttl = '拖拽旋转 · 点击蓝/红球选关节';
else
    ttl = [ttl '  ·  拖拽旋转 · 点击圆球选关节'];
end
title(ax, ttl, 'Interpreter', 'none');

% 旋转交互
try
    rotate3d(fig, 'on');
catch
end

% 存视角：在旋转结束时更新
fig.WindowButtonUpFcn = @(~,~) storeView(ax);
ax.UserData.View = ax.View;
ax.UserData.Markers = markers;

figure(fig);
drawnow limitrate;
end

function localJointClick(jIdx, jName, clickFcn)
if isempty(clickFcn), return; end
try
    clickFcn(jIdx, jName);
catch
end
end

function storeView(ax)
if isvalid(ax)
    ax.UserData.View = ax.View;
end
end

function y = ternary(cond, a, b)
if cond, y = a; else, y = b; end
end
