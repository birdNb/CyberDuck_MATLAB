function ax = livePoseFigure(qOrMap, varargin)
%LIVEPOSEFIGURE 刷新机器人姿态。
% 若传入 Parent（axes/uiaxes），画在该坐标轴（嵌进 GUI）；
% 否则沿用独立窗口「CyberDuck 实时姿态」。
p = inputParser;
addParameter(p, 'FigureName', 'CyberDuck 实时姿态', @ischar);
addParameter(p, 'Parent', [], @(x) isempty(x) || isgraphics(x));
addParameter(p, 'Title', '实时姿态', @ischar);
parse(p, varargin{:});

if ~isempty(p.Results.Parent) && isvalid(p.Results.Parent)
    cyberduck.showPoseOnAxes(p.Results.Parent, qOrMap, 'Title', p.Results.Title);
    ax = p.Results.Parent;
    return;
end

persistent robotFig robotAx
fig = findobj('Type', 'figure', 'Name', p.Results.FigureName);
if isempty(fig) || ~isvalid(fig)
    fig = figure('Name', p.Results.FigureName, 'Color', 'w', ...
        'NumberTitle', 'off', 'Position', [100 100 720 540]);
    robotAx = axes('Parent', fig);
else
    fig = fig(1);
    if isempty(robotAx) || ~isvalid(robotAx)
        robotAx = findobj(fig, 'Type', 'axes');
        if isempty(robotAx)
            robotAx = axes('Parent', fig);
        else
            robotAx = robotAx(1);
        end
    end
end
robotFig = fig; %#ok<NASGU>
cyberduck.showPoseOnAxes(robotAx, qOrMap, 'Title', p.Results.Title);
ax = robotAx;
end
