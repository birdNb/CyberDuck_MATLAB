function CyberDuckMotionEditor()
%CYBERDUCKMOTIONEDITOR 剪映式动作编辑器。
%
% 左上：机器人预览（右键旋转；左键点机体选关节）
% 左下：关节配置（关节° / 时长 / 追加·插入·删除）
% 右上：整片关键帧序列表
% 右下：时间轴与播放设置（Δt / Hz / 插值 / 播放头）

cat = cyberduck.loadCatalog();
order = cat.actuated_joint_order;
nJ = numel(order);
homeRad = cyberduck.qFromMap(cat.home_joint_pos, order);
homeDeg = rad2deg(homeRad);
shortNames = shortenJointNames(order);

old = [findobj('Type','figure','Name','CyberDuck 动作关键帧编辑器'); ...
       findobj('Type','figure','Name','CyberDuck 交互预览'); ...
       findobj('Type','figure','Name','CyberDuck 实时姿态'); ...
       findobj('Type','figure','Name','CyberDuck_preview_hidden')];
if ~isempty(old), try close(old); catch, end; end

C = struct( ...
    'bg',[0.11 0.12 0.14], 'panel',[0.16 0.17 0.20], 'panel2',[0.20 0.21 0.24], ...
    'line',[0.30 0.32 0.36], 'text',[0.92 0.93 0.95], 'muted',[0.60 0.62 0.66], ...
    'accent',[0.32 0.64 0.82], 'good',[0.34 0.72 0.56], 'warn',[0.92 0.62 0.28], ...
    'danger',[0.86 0.38 0.38], 'track',[0.14 0.15 0.17], ...
    'clip',[0.26 0.46 0.60], 'clipOn',[0.34 0.68 0.86]);

S = struct();
S.order=order; S.cat=cat; S.seq=[]; S.fingerprint='';
S.selectedRow=1; S.selectedJoint=1;
S.playing=false; S.updating=false; S.previewReady=false;
S.robot=cyberduck.buildRigidBodyTree();
S.markers=gobjects(nJ,1); S.jointPos=zeros(nJ,3);
S.linkNames=cell(1,nJ);
for ii=1:nJ, S.linkNames{ii}=regexprep(order{ii},'_joint$','_link'); end
S.lastPreviewTic=0; S.camva=[]; S.axLim=[]; S.viewAzEl=[135 22];
S.orbiting=false; S.orbitLast=[];
S.defaultDt=0.50;
S.tlDrag=''; S.tlDragIdx=0; S.tlDragOrigin=0; S.tlDragData=[];
S.playT=0;

fig = figure('Name','CyberDuck 动作关键帧编辑器', ...
    'NumberTitle','off','MenuBar','none','ToolBar','none', ...
    'Color',C.bg,'Position',[40 30 1460 860], ...
    'CloseRequestFcn',@onClose, ...
    'WindowButtonDownFcn',@onMouseDown, ...
    'WindowButtonUpFcn',@onMouseUp, ...
    'WindowButtonMotionFcn',@onMouseMove, ...
    'WindowScrollWheelFcn',@(~,~)[]);

%% 顶栏
pTop = uipanel(fig,'Units','normalized','Position',[0 0.94 1 0.06], ...
    'BackgroundColor',C.panel,'BorderType','none');
uicontrol(pTop,'Style','text','String','CyberDuck  Motion', ...
    'Units','normalized','Position',[0.012 0.18 0.16 0.64], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.accent, ...
    'FontSize',13,'FontWeight','bold','HorizontalAlignment','left');
uicontrol(pTop,'Style','text','String','左下改关节 · 右表编序列 · 右下时间轴预览/改时长', ...
    'Units','normalized','Position',[0.18 0.28 0.36 0.48], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9, ...
    'HorizontalAlignment','left');
ddPreset = uicontrol(pTop,'Style','popupmenu', ...
    'String',{'(当前工程)','home_hold','nod_hello','lean_forward'}, ...
    'Units','normalized','Position',[0.56 0.22 0.11 0.56], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text);
mkBtn(pTop,'加载',[0.68 0.18 0.05 0.64],C.panel2,@onLoadPreset);
mkBtn(pTop,'生成序列',[0.74 0.18 0.07 0.64],C.accent,@onBuild);
mkBtn(pTop,'孪生确认',[0.82 0.18 0.07 0.64],C.good,@onConfirm);
mkBtn(pTop,'导出',[0.90 0.18 0.07 0.64],C.warn,@onExecute);

%% 左上：预览
% 注意：不要用 uipanel 盖住 axes（panel 会挡在上层导致“看不见”）；
% 也不要把 show 的 Parent 设到 panel 子 axes（R2022a 常画不出来）。
uicontrol(fig,'Style','text', ...
    'String','三维预览  ·  右键拖拽旋转  ·  左键点机体选关节（黄箭头保留）', ...
    'Units','normalized','Position',[0.01 0.905 0.50 0.028], ...
    'BackgroundColor',C.bg,'ForegroundColor',C.muted, ...
    'FontSize',9,'HorizontalAlignment','left');
ax = axes('Parent', fig, 'Units', 'normalized', ...
    'Position', [0.01 0.225 0.50 0.675], ...
    'Color', [1 1 1], 'XColor', [0.4 0.4 0.4], 'YColor', [0.4 0.4 0.4], ...
    'ZColor', [0.4 0.4 0.4], 'Box', 'on');
mkBtn(pTop, '刷新预览', [0.48 0.18 0.07 0.64], C.panel2, @onForceRedraw);

%% 左下：关节配置
pJoint = uipanel(fig,'Units','normalized','Position',[0.01 0.035 0.50 0.180], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text, ...
    'Title',' 关节配置（°)','FontSize',9,'HighlightColor',C.line,'BorderType','line');

uicontrol(pJoint,'Style','text','String','关节', ...
    'Units','normalized','Position',[0.015 0.58 0.08 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
ddJoint = uicontrol(pJoint,'Style','popupmenu','String',shortNames, ...
    'Units','normalized','Position',[0.09 0.55 0.22 0.34], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onJointPick,'Value',1);
sldJoint = uicontrol(pJoint,'Style','slider', ...
    'Units','normalized','Position',[0.33 0.62 0.42 0.20], ...
    'Min',jointLimDeg(1,1),'Max',jointLimDeg(1,2),'Value',homeDeg(1), ...
    'BackgroundColor',C.panel2,'Callback',@onJointSlid);
try, addlistener(sldJoint,'ContinuousValueChange',@onJointSliding); catch, end
edtJoint = uicontrol(pJoint,'Style','edit','String',sprintf('%.1f',homeDeg(1)), ...
    'Units','normalized','Position',[0.77 0.55 0.12 0.34], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onJointTyped);
uicontrol(pJoint,'Style','text','String','°', ...
    'Units','normalized','Position',[0.90 0.58 0.05 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted);

uicontrol(pJoint,'Style','text','String','时长', ...
    'Units','normalized','Position',[0.015 0.12 0.08 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
edtDur = uicontrol(pJoint,'Style','edit','String','0.50', ...
    'Units','normalized','Position',[0.09 0.10 0.10 0.34], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onDurationEdit);
uicontrol(pJoint,'Style','text','String','秒', ...
    'Units','normalized','Position',[0.20 0.12 0.05 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
lblKfInfo = uicontrol(pJoint,'Style','text','String','KF#1  t=0.00s', ...
    'Units','normalized','Position',[0.26 0.12 0.36 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.accent,'FontSize',9,'HorizontalAlignment','left');
mkBtn(pJoint,'追加',[0.64 0.08 0.10 0.38],C.panel2,@onAddKf);
mkBtn(pJoint,'插入',[0.75 0.08 0.10 0.38],C.panel2,@onInsertKf);
mkBtn(pJoint,'删除',[0.86 0.08 0.11 0.38],C.danger,@onDelKf);

%% 右上：整片序列表
pTable = uipanel(fig,'Units','normalized','Position',[0.52 0.225 0.47 0.705], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text, ...
    'Title',' 关键帧序列表','FontSize',9,'HighlightColor',C.line,'BorderType','line');

tbl = uitable(pTable,'Units','normalized','Position',[0.015 0.03 0.97 0.94], ...
    'ColumnName',[{'t_s'},shortNames],'ColumnEditable',true(1,nJ+1), ...
    'Data',[0,homeDeg],'RowName','numbered', ...
    'BackgroundColor',[C.panel2; C.panel],'ForegroundColor',C.text,'FontSize',9, ...
    'CellSelectionCallback',@onSelect,'CellEditCallback',@onEdit);

%% 右下：时间轴 / 播放设置
pTl = uipanel(fig,'Units','normalized','Position',[0.52 0.035 0.47 0.180], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text, ...
    'Title',' 时间轴  ·  拖黄线=预览  ·  拖色块右缘=改时长  ·  点色块=选中', ...
    'FontSize',8,'HighlightColor',C.line,'BorderType','line');

uicontrol(pTl,'Style','text','String','Δt', ...
    'Units','normalized','Position',[0.01 0.70 0.05 0.24], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',8);
edtDt = uicontrol(pTl,'Style','edit','String','0.50', ...
    'Units','normalized','Position',[0.055 0.72 0.08 0.22], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text);
uicontrol(pTl,'Style','text','String','Hz', ...
    'Units','normalized','Position',[0.145 0.70 0.04 0.24], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',8);
edtFs = uicontrol(pTl,'Style','edit','String','50', ...
    'Units','normalized','Position',[0.185 0.72 0.07 0.22], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text);
ddMethod = uicontrol(pTl,'Style','popupmenu','String',{'pchip','linear','spline'}, ...
    'Units','normalized','Position',[0.265 0.70 0.12 0.26], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Value',1);
btnPlay = mkBtn(pTl,'▶',[0.40 0.68 0.07 0.28],C.good,@onPlay);
mkBtn(pTl,'停',[0.48 0.68 0.07 0.28],C.panel2,@onStop);
mkBtn(pTl,'重排',[0.56 0.68 0.09 0.28],C.panel2,@onRespace);
uicontrol(pTl,'Style','text','String','速', ...
    'Units','normalized','Position',[0.66 0.70 0.04 0.24], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',8);
sldSpeed = uicontrol(pTl,'Style','slider', ...
    'Units','normalized','Position',[0.70 0.76 0.14 0.14], ...
    'Min',0.25,'Max',3,'Value',1,'BackgroundColor',C.panel2);
lblTime = uicontrol(pTl,'Style','text','String','t = 0.00 s', ...
    'Units','normalized','Position',[0.85 0.70 0.14 0.24], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.accent, ...
    'FontSize',9,'FontWeight','bold','HorizontalAlignment','left');
status = uicontrol(pTl,'Style','text', ...
    'String','就绪：拖黄线预览；拖色块右缘改时长。', ...
    'Units','normalized','Position',[0.01 0.52 0.98 0.16], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted, ...
    'FontSize',8,'HorizontalAlignment','left');

% 细轨道 axes
axTl = axes('Parent',pTl,'Units','normalized','Position',[0.02 0.10 0.96 0.38], ...
    'Color',C.track,'XColor',C.muted,'YColor','none','YTick',[],'Box','on');
ylim(axTl,[0 1]); xlim(axTl,[0 1]);
hold(axTl,'on');
S.tlPlayhead = plot(axTl,[0 0],[0 1],'-','Color',[1 0.82 0.25], ...
    'LineWidth',1.2,'HitTest','off');
hold(axTl,'off');

%% 启动
drawnow;
refreshPreview(homeRad,'HOME','full');
syncJointEditor();
redrawTimeline();
updateDurationField();
updateTimelineLimits();

%% ===== helpers =====
    function h = mkBtn(parent,label,pos,bg,cb)
        h = uicontrol(parent,'Style','pushbutton','String',label, ...
            'Units','normalized','Position',pos, ...
            'BackgroundColor',bg,'ForegroundColor',C.text, ...
            'FontSize',9,'FontWeight','bold','Callback',cb);
    end

    function lim = jointLimDeg(j, which)
        lim2 = [-180 180];
        jn = order{j};
        if isfield(cat,'limits_rad') && isfield(cat.limits_rad,jn)
            limR = cat.limits_rad.(jn);
            if iscell(limR), limR = cell2mat(limR); end
            lim2 = rad2deg(limR(:).');
        end
        if nargin>=2, lim=lim2(which); else, lim=lim2; end
    end

    function data = tableDataDeg()
        data = tbl.Data;
        if iscell(data), data = cell2mat(data); end
    end

    function setTableDeg(dataDeg)
        S.updating = true; tbl.Data = dataDeg; S.updating = false;
        S.seq = [];
        redrawTimeline(); updateTimelineLimits(); updateDurationField();
    end

    function durs = keyframeDurations(data)
        n = size(data,1); durs = zeros(n,1);
        if n==1, durs(1)=S.defaultDt; return; end
        durs(1:n-1)=diff(data(:,1)); durs(n)=S.defaultDt;
        durs = max(durs,0.02);
    end

    function data = applyDurationToRow(data,row,dur)
        dur=max(dur,0.02); n=size(data,1); row=max(1,min(row,n));
        if row < n
            shift = dur - (data(row+1,1)-data(row,1));
            data(row+1:end,1) = data(row+1:end,1) + shift;
        else
            S.defaultDt = dur;
        end
        for i=2:size(data,1)
            if data(i,1)<=data(i-1,1), data(i,1)=data(i-1,1)+0.02; end
        end
    end

    function qRad = rowQRad(row)
        data=tableDataDeg(); row=max(1,min(row,size(data,1)));
        qRad=deg2rad(data(row,2:end));
    end

    function v = editNum(h,defv)
        v=str2double(get(h,'String')); if isnan(v), v=defv; end
    end

    function setStatus(msg)
        if ~isempty(S.fingerprint)
            status.String = sprintf('%s | fp %s', msg, S.fingerprint);
        else
            status.String = msg;
        end
    end

    function tMax = timelineEnd()
        data = tableDataDeg();
        durs = keyframeDurations(data);
        tMax = max(data(end,1)+durs(end), 1e-3);
        if ~isempty(S.seq), tMax = max(tMax, S.seq.t(end)); end
    end

%% ===== 预览（axes 挂 figure；避免 uipanel 导致 show 空白）=====
    function refreshPreview(qRad, ttl, mode)
        if nargin<2||isempty(ttl), ttl=sprintf('KF#%d',S.selectedRow); end
        if nargin<3||isempty(mode)
            if S.previewReady, mode='fast'; else, mode='full'; end
        end
        cfg = cyberduck.applyConfig(S.robot, qRad);
        try
            if ~isvalid(ax)
                setStatus('预览坐标轴已失效，请点「刷新预览」');
                return;
            end
            set(0, 'CurrentFigure', fig);
            set(fig, 'CurrentAxes', ax);

            useFast = strcmp(mode,'fast') && S.previewReady;
            if useFast
                try
                    show(S.robot, cfg, 'Parent', ax, 'Frames','off', ...
                        'Visuals','on', 'PreservePlot', false, 'FastUpdate', true);
                catch
                    useFast = false;
                end
            end
            if ~useFast
                % 完整重绘（可靠）
                delete(ax.Children);
                show(S.robot, cfg, 'Parent', ax, 'Frames','off', ...
                    'Visuals','on', 'PreservePlot', false);
            end

            view(ax, S.viewAzEl(1), S.viewAzEl(2));
            ax.Color = [1 1 1];
            grid(ax, 'on');
            daspect(ax, [1 1 1]);
            try, axis(ax, 'vis3d'); catch, axis(ax, 'equal'); end

            nP = numel(findall(ax, 'Type', 'patch'));
            if nP == 0
                % 网格可能没挂上：打开坐标系保底可见
                show(S.robot, cfg, 'Parent', ax, 'Frames','on', ...
                    'Visuals','on', 'PreservePlot', false);
                nP = numel(findall(ax, 'Type', 'patch'));
            end

            if isempty(S.axLim) || any(~isfinite(S.axLim))
                axis(ax, 'tight');
                S.axLim = axis(ax);
                S.camva = camva(ax);
            else
                try, axis(ax, S.axLim); catch, end
                if ~isempty(S.camva) && isfinite(S.camva)
                    try, camva(ax, S.camva); catch, end
                end
            end

            ensureMarkers();
            updateMarkers(cfg);
            tagPatchesWithJoints();
            title(ax, sprintf('%s', ttl), ...
                'Color', [0.15 0.16 0.18], 'FontSize', 10, 'Interpreter', 'none');
            try, zoom(fig,'off'); pan(fig,'off'); catch, end
            S.viewAzEl = ax.View;
            S.previewReady = (nP > 0);
            if nP == 0
                setStatus('预览仍无模型：请点「刷新预览」，并确认 robot/meshes 下有 STL');
            end
            drawnow limitrate;
        catch ME
            S.previewReady = false;
            setStatus(['预览失败: ' ME.message]);
        end
    end

    function onForceRedraw(~, ~)
        S.previewReady = false;
        S.axLim = [];
        S.camva = [];
        refreshPreview(rowQRad(S.selectedRow), sprintf('关键帧 #%d', S.selectedRow), 'full');
        setStatus('已强制重绘机器人预览');
    end

    function applyCameraLock()
        if ~isempty(S.axLim) && all(isfinite(S.axLim))
            try, axis(ax, S.axLim); catch, end
        end
        if ~isempty(S.camva) && isfinite(S.camva)
            try, camva(ax, S.camva); catch, end
        end
        try, zoom(fig,'off'); pan(fig,'off'); catch, end
        S.viewAzEl = ax.View;
    end

    function ensureMarkers()
        % show 会清掉旧图元，每次重建可点击关节点
        try, delete(S.markers(isgraphics(S.markers))); catch, end
        if isfield(S,'selArrow') && any(isgraphics(S.selArrow))
            try, delete(S.selArrow(isgraphics(S.selArrow))); catch, end
        end
        S.selArrow = gobjects(0);
        hold(ax,'on');
        for j=1:nJ
            jj = j;
            S.markers(j)=plot3(ax,0,0,0,'o','MarkerSize',11, ...
                'MarkerFaceColor',[0.2 0.55 0.85],'MarkerEdgeColor',[0.1 0.1 0.1], ...
                'LineWidth',1.0, ...
                'PickableParts','all','HitTest','on','Tag',sprintf('jm%d',j), ...
                'ButtonDownFcn',@(~,~) selectJointForEdit(jj));
        end
        hold(ax,'off');
    end

    function updateMarkers(cfg)
        for j=1:nJ
            try
                T=getTransform(S.robot,cfg,S.linkNames{j}); pt=T(1:3,4).';
            catch
                pt=[nan nan nan];
            end
            S.jointPos(j,:)=pt;
            if ~isgraphics(S.markers(j)), continue; end
            set(S.markers(j),'XData',pt(1),'YData',pt(2),'ZData',pt(3));
            if j==S.selectedJoint
                set(S.markers(j),'MarkerFaceColor',[1 0.45 0.15],'MarkerSize',15, ...
                    'MarkerEdgeColor',[1 0.85 0.2],'LineWidth',1.6);
            else
                set(S.markers(j),'MarkerFaceColor',[0.2 0.55 0.85],'MarkerSize',11, ...
                    'MarkerEdgeColor',[0.1 0.1 0.1],'LineWidth',1.0);
            end
        end
        drawSelectionArrow(cfg);
    end

    function drawSelectionArrow(cfg)
        if isfield(S,'selArrow') && any(isgraphics(S.selArrow))
            try, delete(S.selArrow(isgraphics(S.selArrow))); catch, end
        end
        S.selArrow = gobjects(0);
        j = S.selectedJoint;
        if j<1 || j>nJ, return; end
        pt = S.jointPos(j,:);
        if any(~isfinite(pt)), return; end
        try
            T = getTransform(S.robot, cfg, S.linkNames{j});
            zdir = T(1:3,3).';
        catch
            zdir = [0 0 1];
        end
        len = 0.045;
        hold(ax,'on');
        S.selArrow = quiver3(ax, pt(1),pt(2),pt(3), ...
            zdir(1)*len, zdir(2)*len, zdir(3)*len, 0, ...
            'Color',[1 0.82 0.2], 'LineWidth',2.2, 'MaxHeadSize',1.2, ...
            'HitTest','off','PickableParts','none');
        hold(ax,'off');
    end

    function highlightOnly()
        for j=1:nJ
            if ~isgraphics(S.markers(j)), continue; end
            if j==S.selectedJoint
                set(S.markers(j),'MarkerFaceColor',[1 0.45 0.15],'MarkerSize',15, ...
                    'MarkerEdgeColor',[1 0.85 0.2],'LineWidth',1.6);
            else
                set(S.markers(j),'MarkerFaceColor',[0.2 0.55 0.85],'MarkerSize',11, ...
                    'MarkerEdgeColor',[0.1 0.1 0.1],'LineWidth',1.0);
            end
        end
        try
            cfg = cyberduck.applyConfig(S.robot, rowQRad(S.selectedRow));
            drawSelectionArrow(cfg);
        catch
        end
    end

    function tagPatchesWithJoints()
        % 把网格 patch 标成 jmN，点击机体即可命中对应关节
        try
            patches = findall(ax, 'Type', 'patch');
        catch
            return;
        end
        valid = all(isfinite(S.jointPos), 2);
        if ~any(valid), return; end
        for i = 1:numel(patches)
            p = patches(i);
            try
                V = p.Vertices;
                if isempty(V) || size(V,1) < 3, continue; end
                c = mean(V, 1);
                d = sum((S.jointPos - c).^2, 2);
                d(~valid) = Inf;
                [bestD, j] = min(d);
                if ~isfinite(bestD), continue; end
                p.Tag = sprintf('jm%d', j);
                p.PickableParts = 'visible';
                p.HitTest = 'on';
            catch
            end
        end
    end

%% ===== 细轨道时间轴 =====
    function redrawTimeline()
        data = tableDataDeg();
        n = size(data,1);
        durs = keyframeDurations(data);
        tEnd = max(data(end,1)+durs(end), 1e-3);

        cla(axTl); hold(axTl,'on');
        axTl.Color = C.track;
        xlim(axTl,[0 tEnd]); ylim(axTl,[0 1]);

        % 细轨道背景条
        patch(axTl,[0 tEnd tEnd 0],[0.38 0.38 0.62 0.62], [0.18 0.19 0.22], ...
            'EdgeColor','none','HitTest','off');

        for i=1:n
            t0 = data(i,1);
            if i<n, t1=data(i+1,1); else, t1=t0+durs(i); end
            if i==S.selectedRow, fc=C.clipOn; else, fc=C.clip; end
            h = patch(axTl,[t0 t1 t1 t0],[0.40 0.40 0.60 0.60], fc, ...
                'EdgeColor',[0.85 0.9 0.95],'LineWidth',0.8, ...
                'Tag',sprintf('clip%d',i));
            h.ButtonDownFcn = @(~,~)[]; % 由窗口鼠标统一处理
            if (t1-t0) > tEnd*0.04
                text(axTl,(t0+t1)/2,0.50,sprintf('%d·%.2fs',i,t1-t0), ...
                    'Color',[1 1 1],'FontSize',7,'FontWeight','bold', ...
                    'HorizontalAlignment','center','HitTest','off','Interpreter','none');
            end
            % 右缘把手（可拖改时长）
            plot(axTl,[t1 t1],[0.36 0.64],'-','Color',[1 1 1], ...
                'LineWidth',2,'Tag',sprintf('edge%d',i),'HitTest','off');
        end

        th = sldTimeValue();
        S.tlPlayhead = plot(axTl,[th th],[0.2 0.8],'-', ...
            'Color',[1 0.82 0.2],'LineWidth',1.4,'HitTest','off');
        % 播放头小三角
        plot(axTl, th, 0.82, 'v', 'MarkerFaceColor',[1 0.82 0.2], ...
            'MarkerEdgeColor','none','MarkerSize',6,'HitTest','off');

        hold(axTl,'off');
        set(axTl,'XColor',C.muted,'YTick',[],'Box','on','Layer','top');
        axTl.ButtonDownFcn = []; % 走全局鼠标
    end

    function th = sldTimeValue()
        % 用内部记录的当前时间
        if isfield(S,'playT') && ~isempty(S.playT)
            th = S.playT;
        else
            th = 0;
        end
        th = min(max(th,0), timelineEnd());
    end

    function setPlayT(t, doPreview)
        if nargin<2, doPreview=true; end
        t = min(max(t,0), timelineEnd());
        S.playT = t;
        lblTime.String = sprintf('t = %.2fs', t);
        if isgraphics(S.tlPlayhead)
            set(S.tlPlayhead,'XData',[t t]);
        end
        if doPreview
            qRad = poseAtTimeRad(t);
            data = tableDataDeg();
            [~,ik]=min(abs(data(:,1)-t));
            if abs(data(ik,1)-t)<1e-6
                refreshPreview(qRad,sprintf('关键帧 #%d',ik),'fast');
            else
                refreshPreview(qRad,sprintf('t=%.2fs',t),'fast');
            end
        end
    end

    function updateTimelineLimits()
        setPlayT(sldTimeValue(), false);
        redrawTimeline();
    end

    function updateDurationField()
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        durs=keyframeDurations(data);
        edtDur.String=sprintf('%.2f',durs(row));
        j=max(1,min(S.selectedJoint,nJ));
        v=data(row,j+1);
        lblKfInfo.String=sprintf('KF#%d  %s=%.1f°  t=%.2fs',row,shortNames{j},v,data(row,1));
    end

    function t = timeFromPointer()
        cp = get(axTl,'CurrentPoint');
        t = cp(1,1);
        xl = xlim(axTl);
        t = min(max(t, xl(1)), xl(2));
    end

    function [mode, idx] = hitTimeline()
        % 返回 drag mode 与关键帧索引
        mode='scrub'; idx=0;
        data=tableDataDeg(); n=size(data,1); durs=keyframeDurations(data);
        t = timeFromPointer();
        tEnd = timelineEnd();
        tol = max(0.012*tEnd, 0.03); % 边缘命中容差

        % 播放头优先
        if abs(t - sldTimeValue()) <= tol
            mode='playhead'; return;
        end

        for i=n:-1:1
            t0=data(i,1);
            if i<n, t1=data(i+1,1); else, t1=t0+durs(i); end
            if abs(t-t1) <= tol
                mode='edgeR'; idx=i; return;
            end
            if t>=t0 && t<=t1
                mode='clip'; idx=i; return;
            end
        end
    end

%% ===== 鼠标总控 =====
    function onMouseDown(~,~)
        if S.playing, return; end
        sel = fig.SelectionType;
        cp = get(fig,'CurrentPoint');

        % ---- 时间轴交互 ----
        if isOverAxes(cp, axTl) && (strcmp(sel,'normal')||strcmp(sel,'open'))
            [mode, idx] = hitTimeline();
            S.tlDrag = mode;
            S.tlDragIdx = idx;
            S.tlDragOrigin = timeFromPointer();
            S.tlDragData = tableDataDeg();
            if strcmp(mode,'clip') && idx>0
                S.selectedRow = idx;
                showRow(idx, false); % 不重绘轨道中断拖动
                updateDurationField();
                % 同时开始 scrub
                S.tlDrag = 'playhead';
            elseif strcmp(mode,'scrub') || strcmp(mode,'playhead')
                setPlayT(timeFromPointer(), true);
                S.tlDrag = 'playhead';
            end
            return;
        end

        % ---- 三维视图：左键点选关节 → 同步「关节配置」 ----
        if ~isOverAxes(cp, ax), return; end
        if strcmp(sel,'alt') || strcmp(sel,'extend')
            S.orbiting = true; S.orbitLast = cp; return;
        end
        if strcmp(sel,'normal')
            jIdx = [];
            try
                jIdx = jointIndexFromGraphics(hittest(fig));
            catch
            end
            if isempty(jIdx)
                jIdx = nearestJointFromClick();
            end
            if ~isempty(jIdx)
                selectJointForEdit(jIdx);
            else
                setStatus('未点到关节：请点蓝色关节点或机体连杆');
            end
        end
    end

    function onMouseMove(~,~)
        % 轨道拖动
        if ~isempty(S.tlDrag)
            t = timeFromPointer();
            switch S.tlDrag
                case 'playhead'
                    setPlayT(t, true);
                    % 轻量更新播放头，避免每帧全量 redrawTimeline
                    if isgraphics(S.tlPlayhead)
                        set(S.tlPlayhead,'XData',[t t]);
                    end
                case 'edgeR'
                    if S.tlDragIdx < 1, return; end
                    data = S.tlDragData;
                    row = S.tlDragIdx;
                    if row < size(data,1)
                        % 新时长 = 指针时间 - 当前帧起点
                        dur = max(0.02, t - data(row,1));
                        data2 = applyDurationToRow(data, row, dur);
                    else
                        dur = max(0.02, t - data(row,1));
                        data2 = data; S.defaultDt = dur;
                    end
                    S.updating = true; tbl.Data = data2; S.updating = false;
                    S.seq = [];
                    S.selectedRow = row;
                    edtDur.String = sprintf('%.2f', dur);
                    lblKfInfo.String = sprintf('KF#%d  时长 %.2fs', row, dur);
                    redrawTimeline();
                    setPlayT(min(t, timelineEnd()), false);
                otherwise
            end
            return;
        end

        % 右键旋转
        if ~S.orbiting || isempty(S.orbitLast), return; end
        cp = get(fig,'CurrentPoint');
        d = cp - S.orbitLast; S.orbitLast = cp;
        azel = ax.View;
        azel(1)=azel(1)-d(1)*0.35; azel(2)=min(max(azel(2)+d(2)*0.35,-89),89);
        view(ax, azel(1), azel(2));
        S.viewAzEl = azel;
        applyCameraLock();
        drawnow limitrate;
    end

    function onMouseUp(~,~)
        if ~isempty(S.tlDrag)
            was = S.tlDrag; idx = S.tlDragIdx;
            S.tlDrag=''; S.tlDragIdx=0;
            if strcmp(was,'edgeR')
                redrawTimeline(); updateDurationField(); updateTimelineLimits();
                setStatus(sprintf('已调整 KF#%d 时长', idx));
            end
        end
        S.orbiting=false; S.orbitLast=[];
        applyCameraLock();
    end

    function tf = isOverPanel(cp, panel)
        try
            pos=getpixelposition(panel,true);
            tf = cp(1)>=pos(1)&&cp(1)<=pos(1)+pos(3)&&cp(2)>=pos(2)&&cp(2)<=pos(2)+pos(4);
        catch, tf=false;
        end
    end

    function tf = isOverAxes(cp, axh)
        try
            pos=getpixelposition(axh,true);
            tf = cp(1)>=pos(1)&&cp(1)<=pos(1)+pos(3)&&cp(2)>=pos(2)&&cp(2)<=pos(2)+pos(4);
        catch, tf=false;
        end
    end

    function jIdx = jointIndexFromGraphics(obj)
        jIdx = []; o = obj;
        for k = 1:20
            if ~isgraphics(o), break; end
            jIdx = parseJointMarkerTag(o);
            if ~isempty(jIdx), return; end
            name = resolveLinkName(o);
            jIdx = linkNameToJointIdx(name);
            if ~isempty(jIdx), return; end
            try, o = get(o,'Parent'); catch, break; end
        end
        jIdx = [];
    end

    function jIdx = parseJointMarkerTag(obj)
        jIdx = [];
        try
            t = get(obj, 'Tag');
        catch
            return;
        end
        if ~(ischar(t) || isstring(t)), return; end
        t = char(t);
        if strncmp(t, 'jm', 2)
            v = str2double(t(3:end));
            if ~isnan(v) && v>=1 && v<=nJ, jIdx = v; end
            return;
        end
        if startsWith(t, 'joint_marker_')
            v = str2double(t(14:end));
            if ~isnan(v) && v>=1 && v<=nJ, jIdx = v; end
        end
    end

    function name = resolveLinkName(obj)
        name=''; o=obj;
        for k=1:15
            if ~isgraphics(o), break; end
            for prop={'Tag','DisplayName'}
                try
                    t=get(o,prop{1});
                    if (ischar(t)||isstring(t))
                        t=char(t);
                        if contains(t,'_link')||contains(t,'_joint')||contains(t,'hip')||contains(t,'calf')||contains(t,'ankle')||contains(t,'neck')||contains(t,'head')||contains(t,'mouth')
                            name=t; return;
                        end
                    end
                catch
                end
            end
            try
                ud=get(o,'UserData');
                if isstruct(ud)&&isfield(ud,'BodyName'), name=ud.BodyName; return; end
                if ischar(ud)||isstring(ud), name=char(ud); return; end
            catch
            end
            try, o=get(o,'Parent'); catch, break; end
        end
    end

    function jIdx = linkNameToJointIdx(name)
        jIdx=[];
        if ~(ischar(name)||isstring(name)), return; end
        name=char(name); if isempty(name), return; end
        if contains(name,'roller')
            if contains(name,'r_'), jIdx=find(strcmp(order,'r_ankle_joint'),1);
            else, jIdx=find(strcmp(order,'l_ankle_joint'),1); end
            return;
        end
        jname=name;
        if endsWith(jname,'_link'), jname=[jname(1:end-5) '_joint']; end
        if ~endsWith(jname,'_joint'), jname=[jname '_joint']; end
        jIdx=find(strcmp(order,jname),1);
        if ~isempty(jIdx), return; end
        % 宽松匹配：名字里含 shortNames
        for j=1:nJ
            if contains(name, shortNames{j}) || contains(name, order{j})
                jIdx=j; return;
            end
        end
    end

    function jIdx = nearestJointFromClick()
        % 用相机射线到关节点的最短距离选关节（比近裁剪面点更准）
        jIdx = [];
        try
            cp = get(ax, 'CurrentPoint');
            p0 = cp(1,1:3); p1 = cp(2,1:3);
            dir = p1 - p0; nd = norm(dir);
            if nd < eps, return; end
            dir = dir / nd;
            valid = all(isfinite(S.jointPos), 2);
            if ~any(valid), return; end
            V = S.jointPos - p0;
            t = V * dir(:);                 % nJ×1 投影长度
            closest = p0 + t * dir;         % nJ×3
            dist = sqrt(sum((S.jointPos - closest).^2, 2));
            dist(~valid | t < 0) = Inf;
            [bestD, best] = min(dist);
            span = max(max(S.jointPos(valid,:),[],1) - min(S.jointPos(valid,:),[],1));
            tol = max(0.04, 0.15 * span);
            if isfinite(bestD) && bestD <= tol
                % 射线附近多个候选时，取更靠近相机的
                near = find(dist <= tol);
                if numel(near) > 1
                    [~,k] = min(t(near));
                    jIdx = near(k);
                else
                    jIdx = best;
                end
            end
        catch
        end
    end

    function selectJointForEdit(jIdx)
        if isempty(jIdx)||jIdx<1||jIdx>nJ, return; end
        S.selectedJoint = round(double(jIdx));
        syncJointEditor();
        highlightOnly();
        % 强制刷新下拉框显示（部分 MATLAB 版本改 Value 后不立刻重绘）
        try
            ddJoint.Value = S.selectedJoint;
            set(ddJoint, 'Value', S.selectedJoint);
        catch
        end
        data = tableDataDeg();
        row = max(1, min(S.selectedRow, size(data,1)));
        v = data(row, S.selectedJoint+1);
        setStatus(sprintf('已选 %s = %.1f° — 拖滑条或改数值调节', ...
            shortNames{S.selectedJoint}, v));
        drawnow;
    end

%% ===== 编辑 =====
    function syncJointEditor()
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        j=max(1,min(S.selectedJoint,nJ)); S.selectedJoint=j;
        lim=jointLimDeg(j);
        v=min(max(data(row,j+1),lim(1)),lim(2));
        S.updating=true;
        try
            set(ddJoint,'Value',j);
            set(sldJoint,'Min',lim(1),'Max',lim(2),'Value',v);
            set(edtJoint,'String',sprintf('%.1f',v));
        catch
            ddJoint.Value=j; sldJoint.Min=lim(1); sldJoint.Max=lim(2);
            sldJoint.Value=v; edtJoint.String=sprintf('%.1f',v);
        end
        S.updating=false;
        updateDurationField();
    end

    function showRow(row, doTl)
        if nargin<2, doTl=true; end
        data=tableDataDeg(); row=max(1,min(row,size(data,1)));
        S.selectedRow=row;
        refreshPreview(deg2rad(data(row,2:end)),sprintf('关键帧 #%d',row),'fast');
        syncJointEditor();
        setPlayT(data(row,1), false);
        updateDurationField();
        if doTl, redrawTimeline(); end
    end

    function applyJointValueDeg(valDeg, live, finalize)
        if nargin<3, finalize=false; end
        if S.updating, return; end
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        j=S.selectedJoint; data(row,j+1)=valDeg;
        S.updating=true; tbl.Data=data; S.updating=false; S.seq=[];
        edtJoint.String=sprintf('%.1f',valDeg);
        if live
            nowt=tic;
            if S.lastPreviewTic==0 || toc(S.lastPreviewTic)>0.025 || finalize
                S.lastPreviewTic=nowt;
                refreshPreview(deg2rad(data(row,2:end)),sprintf('关键帧 #%d',row),'fast');
            end
        end
        if finalize
            setStatus(sprintf('KF#%d  %s = %.1f°',row,shortNames{j},valDeg));
        end
    end

    function qRad = poseAtTimeRad(tQuery)
        if ~isempty(S.seq) && numel(S.seq.t)>=2
            qRad=zeros(1,nJ);
            for j=1:nJ
                qRad(j)=interp1(S.seq.t,S.seq.q(:,j),tQuery,'linear','extrap');
            end
            return;
        end
        data=tableDataDeg(); tK=data(:,1); qK=deg2rad(data(:,2:end));
        if size(qK,1)==1, qRad=qK; return; end
        [tK,ia]=sort(tK); qK=qK(ia,:);
        methods=get(ddMethod,'String'); method=methods{get(ddMethod,'Value')};
        if numel(tK)<3 && ~strcmp(method,'linear'), method='linear'; end
        qRad=zeros(1,nJ);
        for j=1:nJ, qRad(j)=interp1(tK,qK(:,j),tQuery,method,'extrap'); end
    end

%% ===== callbacks =====
    function onSelect(~,event)
        if S.updating||isempty(event.Indices), return; end
        S.selectedRow=event.Indices(1);
        if size(event.Indices,2)>=2 && event.Indices(1,2)>=2
            S.selectedJoint=event.Indices(1,2)-1;
        end
        syncJointEditor(); highlightOnly();
        refreshPreview(rowQRad(S.selectedRow),sprintf('关键帧 #%d',S.selectedRow),'fast');
        data=tableDataDeg(); setPlayT(data(S.selectedRow,1),false);
        updateDurationField(); redrawTimeline();
    end

    function onEdit(~,event)
        if S.updating, return; end
        if ~isempty(event.Indices)
            S.selectedRow=event.Indices(1);
            if event.Indices(1,2)>=2, S.selectedJoint=event.Indices(1,2)-1; end
        end
        S.seq=[]; syncJointEditor();
        refreshPreview(rowQRad(S.selectedRow),sprintf('关键帧 #%d',S.selectedRow),'fast');
        redrawTimeline(); updateTimelineLimits(); updateDurationField();
    end

    function onJointPick(~,~)
        if S.updating, return; end
        S.selectedJoint=ddJoint.Value; syncJointEditor(); highlightOnly();
        setStatus(sprintf('已选 %s — 拖滑条调节角度',shortNames{S.selectedJoint}));
    end
    function onJointSliding(~,~)
        if S.updating, return; end
        applyJointValueDeg(get(sldJoint,'Value'),true,false);
        updateDurationField();
    end
    function onJointSlid(~,~)
        if S.updating, return; end
        applyJointValueDeg(get(sldJoint,'Value'),true,true);
        updateDurationField();
    end
    function onJointTyped(~,~)
        if S.updating, return; end
        v=str2double(get(edtJoint,'String')); if isnan(v), return; end
        lim=jointLimDeg(S.selectedJoint); v=min(max(v,lim(1)),lim(2));
        set(sldJoint,'Value',v); applyJointValueDeg(v,true,true);
        updateDurationField();
    end

    function onDurationEdit(~,~)
        dur=editNum(edtDur,0.5);
        data=applyDurationToRow(tableDataDeg(),S.selectedRow,dur);
        setTableDeg(data); showRow(S.selectedRow);
        setStatus(sprintf('KF#%d 时长=%.2fs',S.selectedRow,dur));
    end

    function onAddKf(~,~)
        data=tableDataDeg(); dt=editNum(edtDt,0.5); S.defaultDt=dt;
        last=data(end,:); last(1)=last(1)+dt;
        setTableDeg([data; last]); showRow(size(tbl.Data,1));
    end

    function onInsertKf(~,~)
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        dt=editNum(edtDt,0.5); newRow=data(row,:);
        if row<size(data,1), newRow(1)=(data(row,1)+data(row+1,1))/2;
        else, newRow(1)=data(row,1)+dt; end
        data=[data(1:row,:); newRow; data(row+1:end,:)];
        for i=2:size(data,1)
            if data(i,1)<=data(i-1,1), data(i,1)=data(i-1,1)+max(dt,0.02); end
        end
        setTableDeg(data); showRow(row+1);
    end

    function onDelKf(~,~)
        data=tableDataDeg();
        if size(data,1)<=1, errordlg('至少保留 1 个关键帧','提示'); return; end
        row=max(1,min(S.selectedRow,size(data,1)));
        data(row,:)=[]; setTableDeg(data); showRow(min(row,size(data,1)));
    end

    function onRespace(~,~)
        data=tableDataDeg(); dt=editNum(edtDt,0.5); S.defaultDt=dt;
        data(:,1)=(0:size(data,1)-1).'*dt;
        setTableDeg(data); showRow(S.selectedRow);
        setStatus(sprintf('已按 Δt=%.2fs 重排',dt));
    end

    function onPlay(~,~)
        if S.playing, return; end
        if isempty(S.seq), onBuild(); if isempty(S.seq), return; end; end
        S.playing=true; set(btnPlay,'Enable','off'); setStatus('播放中…');
        t=S.seq.t(:); q=S.seq.q;
        dt=[diff(t); max(median(diff(t)),1/S.seq.sample_rate_hz)];
        rate=max(sldSpeed.Value,0.05);
        k0=find(t>=sldTimeValue()-1e-9,1,'first'); if isempty(k0), k0=1; end
        for k=k0:numel(t)
            if ~S.playing||~isvalid(fig), break; end
            refreshPreview(q(k,:),sprintf('t=%.2fs',t(k)),'fast');
            setPlayT(t(k), false);
            if isgraphics(S.tlPlayhead), set(S.tlPlayhead,'XData',[t(k) t(k)]); end
            drawnow limitrate; pause(dt(k)/rate);
        end
        S.playing=false;
        if isvalid(fig), set(btnPlay,'Enable','on'); setStatus('播放结束'); end
    end

    function onStop(~,~)
        S.playing=false; set(btnPlay,'Enable','on'); setStatus('已停止');
    end

    function onBuild(~,~)
        data=tableDataDeg(); n=size(data,1);
        if n<2, errordlg('至少 2 个关键帧','提示'); return; end
        kf=struct('t',cell(1,n),'q',cell(1,n));
        for i=1:n, kf(i).t=data(i,1); kf(i).q=deg2rad(data(i,2:end)); end
        presets=get(ddPreset,'String'); name='edited_motion';
        if ddPreset.Value>1, name=presets{ddPreset.Value}; end
        methods=get(ddMethod,'String');
        try
            S.seq=cyberduck.makeSequence(kf,'Name',name, ...
                'SampleRateHz',editNum(edtFs,50),'Method',methods{ddMethod.Value});
            out=cyberduck.saveSequence(S.seq);
            S.fingerprint=cyberduck.sequenceFingerprint(S.seq);
            updateTimelineLimits();
            setStatus(sprintf('已保存 %s：%d关键帧→%d帧',out,n,numel(S.seq.t)));
        catch ME
            setStatus(['生成失败: ' ME.message]); errordlg(ME.message,'校验失败');
        end
    end

    function onConfirm(~,~)
        if isempty(S.seq), onBuild(); end
        if isempty(S.seq), return; end
        try
            setStatus('孪生回放中…'); drawnow;
            cyberduck.confirmInTwin(S.seq,'Backend','rbt','PlaybackSpeed',sldSpeed.Value);
            setStatus('孪生确认完成');
        catch ME
            setStatus(['确认失败: ' ME.message]); errordlg(ME.message,'确认失败');
        end
    end

    function onExecute(~,~)
        if isempty(S.seq), errordlg('请先生成序列','提示'); return; end
        try
            result=cyberduck.executeOnRobot(S.seq,'DryRun',true,'RequireFingerprint',S.fingerprint);
            setStatus(sprintf('已导出 fp=%s',result.fingerprint));
        catch ME
            setStatus(['导出失败: ' ME.message]); errordlg(ME.message,'导出失败');
        end
    end

    function onLoadPreset(~,~)
        presets=get(ddPreset,'String'); v=presets{ddPreset.Value};
        if contains(v,'当前'), return; end
        path=fullfile(cyberduck.projectRoot(),'sequences',[v '.json']);
        if ~isfile(path), cyberduck.createDemoMotions(); end
        seq=cyberduck.loadSequence(path);
        if isfield(seq,'keyframes_t')
            setTableDeg([seq.keyframes_t(:), rad2deg(seq.keyframes_q)]);
        else
            idx=unique(round(linspace(1,numel(seq.t),min(8,numel(seq.t)))));
            setTableDeg([seq.t(idx), rad2deg(seq.q(idx,:))]);
        end
        S.seq=seq; S.fingerprint=cyberduck.sequenceFingerprint(seq);
        if isfield(seq,'sample_rate_hz'), edtFs.String=sprintf('%g',seq.sample_rate_hz); end
        data=tableDataDeg();
        if size(data,1)>=2
            S.defaultDt=median(diff(data(:,1))); edtDt.String=sprintf('%.2f',S.defaultDt);
        end
        S.previewReady=false; % 强制重画可见预览
        showRow(1); setStatus(['已加载 ' v]);
    end

    function onClose(~,~)
        S.playing=false; delete(fig);
    end

try, cyberduck.createDemoMotions(); catch, end
end

function names = shortenJointNames(order)
names=cell(size(order));
for i=1:numel(order), names{i}=regexprep(order{i},'_joint$',''); end
end
