function showPoseOnAxes(target, qOrMap, varargin)
%SHOWPOSEONAXES 刷新机器人姿态到嵌入控件。
%
% R2022a 的 rigidBodyTree/show 不支持 UIAxes，因此：
%   - 若 target 是经典 axes → 直接 show
%   - 若 target 是 uiimage / uiaxes → 在隐藏 figure 里渲染后贴图
%
% Name-Value:
%   Title ('')  标题（贴到图上或 axes title）

p = inputParser;
addParameter(p, 'Title', '', @ischar);
parse(p, varargin{:});

persistent robotObj hidFig hidAx

cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;
if isnumeric(qOrMap)
    q = qOrMap(:).';
else
    q = cyberduck.qFromMap(qOrMap, order);
end

if isempty(robotObj) || ~isvalid(robotObj)
    robotObj = cyberduck.buildRigidBodyTree();
end
cfg = cyberduck.applyConfig(robotObj, q);

% 经典 axes：直接画
if isa(target, 'matlab.graphics.axis.Axes') && isvalid(target)
    show(robotObj, cfg, 'Parent', target, 'Frames', 'off', ...
        'Visuals', 'on', 'PreservePlot', false);
    view(target, 135, 20);
    axis(target, 'equal');
    grid(target, 'on');
    if ~isempty(p.Results.Title)
        title(target, p.Results.Title, 'Interpreter', 'none');
    end
    drawnow limitrate;
    return;
end

% 嵌入路径：隐藏 figure 渲染 → uiimage
if isempty(hidFig) || ~isvalid(hidFig) || isempty(hidAx) || ~isvalid(hidAx)
    hidFig = figure( ...
        'Name', 'CyberDuck_preview_hidden', ...
        'NumberTitle', 'off', ...
        'MenuBar', 'none', ...
        'ToolBar', 'none', ...
        'Color', 'w', ...
        'Visible', 'off', ...
        'HandleVisibility', 'off', ...
        'Position', [100 100 640 480]);
    hidAx = axes('Parent', hidFig);
    show(robotObj, cfg, 'Parent', hidAx, 'Frames', 'off', ...
        'Visuals', 'on', 'PreservePlot', false);
else
    % FastUpdate 在部分版本更流畅；失败则完整重绘
    try
        show(robotObj, cfg, 'Parent', hidAx, 'Frames', 'off', ...
            'Visuals', 'on', 'PreservePlot', false, 'FastUpdate', true);
    catch
        cla(hidAx);
        show(robotObj, cfg, 'Parent', hidAx, 'Frames', 'off', ...
            'Visuals', 'on', 'PreservePlot', false);
    end
end

view(hidAx, 135, 20);
axis(hidAx, 'equal');
grid(hidAx, 'on');
if ~isempty(p.Results.Title)
    title(hidAx, p.Results.Title, 'Interpreter', 'none');
else
    title(hidAx, '');
end
drawnow;

try
    frm = getframe(hidFig);
    rgb = frm.cdata;
catch
    % 无显示器/getframe 失败时用 print
    rgb = print(hidFig, '-RGBImage', '-r100');
end

if isa(target, 'matlab.ui.control.Image') && isvalid(target)
    target.ImageSource = rgb;
elseif isa(target, 'matlab.ui.control.UIAxes') && isvalid(target)
    imshow(rgb, 'Parent', target);
    axis(target, 'image');
    target.XTick = [];
    target.YTick = [];
end
drawnow limitrate;
end
