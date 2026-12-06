function playOnRigidBodyTree(seq, varargin)
%PLAYONRIGIDBODYTREE 刚体树动画回放关节位置序列。
%
% Name-Value:
%   PlaybackSpeed (1.0)  倍速
%   StartTime (0)        从该时刻开始播
%   FigureName ('')     复用同名窗口；空则新建「动态演示: <name>」

p = inputParser;
addParameter(p, 'PlaybackSpeed', 1.0, @isnumeric);
addParameter(p, 'StartTime', 0, @isnumeric);
addParameter(p, 'FigureName', '', @ischar);
parse(p, varargin{:});

robot = cyberduck.buildRigidBodyTree();
fname = p.Results.FigureName;
if isempty(fname)
    fname = ['动态演示: ' seq.name];
end
fig = findobj('Type', 'figure', 'Name', fname);
if isempty(fig) || ~isvalid(fig)
    fig = figure('Name', fname, 'Color', 'w', 'NumberTitle', 'off');
else
    fig = fig(1);
    figure(fig);
    clf(fig);
end
cfg0 = cyberduck.applyConfig(robot, seq.q(1, :));
ax = show(robot, cfg0, 'Parent', fig, 'Frames', 'off', 'PreservePlot', false);
title(ax, sprintf('动态演示（孪生确认）: %s', seq.name), 'Interpreter', 'none');
view(ax, 135, 20);

t = seq.t(:);
dt = [diff(t); max(median(diff(t)), 1/seq.sample_rate_hz)];
rate = max(p.Results.PlaybackSpeed, eps);
k0 = find(t >= p.Results.StartTime - 1e-9, 1, 'first');
if isempty(k0), k0 = 1; end

for k = k0:numel(t)
    if ~isvalid(fig)
        break;
    end
    cfg = cyberduck.applyConfig(robot, seq.q(k, :));
    show(robot, cfg, 'Parent', ax, 'Frames', 'off', 'PreservePlot', false);
    drawnow limitrate;
    pause(dt(k) / rate);
end
end
