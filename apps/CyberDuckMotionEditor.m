function CyberDuckMotionEditor()
%CYBERDUCKMOTIONEDITOR 剪映式动作编辑器。
%
% 左上：机器人预览（右键旋转；左键点机体选关节）
% 左下：关节配置（关节° / 时长 / 追加·插入·删除）
% 右上：整片关键帧序列表
% 右下：时间轴与播放设置（Δt / Hz / 插值 / 播放头）

cat = cyberduck.loadCatalog();
% 表格 / 下拉 / 序列：本机 ID 1–15（machine_joint_order）
order = cat.machine_joint_order;
nJ = numel(order);
homeDeg = cyberduck.defaultPoseDeg(order);
homeRad = deg2rad(homeDeg);
limitsRad = cat.limits_rad;    % 关节限位（rad）；导入 URDF 时整体替换
shortNames = idJointNames(order, cat.machine_joint_labels);

old = [findobj('Type','figure','Name','cyberTwin'); ...
       findobj('Type','figure','Name','CyberDuck 动作关键帧编辑器'); ...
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
S.selArrow=gobjects(0);      % 选中关节的轴线（Tag=selArrow）
S.selTip=gobjects(0); S.selPivot=gobjects(0);
S.axisLocal=zeros(nJ,3);
S.liveData=[];               % 拖动中的表格缓存，松手才写回 uitable
S.overwriteOk={};            % 本次会话已确认可覆盖的示例名
S.imported=false;            % true = 当前关节表来自导入的 URDF
S.urdfPath=''; S.robotName='CyberDuck_V2';
S.linkNames=cell(1,nJ);
for ii=1:nJ, S.linkNames{ii}=regexprep(order{ii},'_joint$','_link'); end
S.lastPreviewTic=0; S.camva=[]; S.axLim=[]; S.viewAzEl=[135 22];
S.orbiting=false; S.orbitLast=[];
S.camTarget=[]; S.camUp=[]; S.userCam=false;
S.viewPending=false; S.panning=false; S.didDrag=false;
S.jointDragging=false; S.jointDragX=[]; S.jointDragAng=0;
S.defaultDt=0.50;
S.tlDrag=''; S.tlDragIdx=0; S.tlDragOrigin=0; S.tlDragData=[];
S.playT=0;
S.tableJointArmed=false;   % true=滚轮改关节角且禁止表格横滑；false=空白处可滚序列视图
S.jTable=[]; S.jScroll=[];
S.viewLockReady=false;     % 首次排好后锁定视野大小，只允许改方位角

fig = figure('Name','cyberTwin', ...
    'NumberTitle','off','MenuBar','none','ToolBar','none', ...
    'Color',C.bg,'Position',[40 30 1460 860], ...
    'CloseRequestFcn',@onClose, ...
    'WindowButtonDownFcn',@onMouseDown, ...
    'WindowButtonUpFcn',@onMouseUp, ...
    'WindowButtonMotionFcn',@onMouseMove, ...
    'WindowScrollWheelFcn',@onScrollWheel);

%% 顶栏
pTop = uipanel(fig,'Units','normalized','Position',[0 0.94 1 0.06], ...
    'BackgroundColor',C.panel,'BorderType','none');
uicontrol(pTop,'Style','text','String','cyberTwin', ...
    'Units','normalized','Position',[0.012 0.18 0.13 0.64], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.accent, ...
    'FontSize',13,'FontWeight','bold','HorizontalAlignment','left');
% 机器人来源：导入外部 URDF / 回到内置 CyberDuck
hImport = mkBtn(pTop,'导入URDF',[0.145 0.18 0.09 0.64],C.accent,@onImportUrdf);
hImport.TooltipString = '选择一个 .urdf 文件：关节表 / 滑条 / 预览按该机器人整体重建';
hBuiltin = mkBtn(pTop,'内置',[0.24 0.18 0.055 0.64],C.panel2,@onResetBuiltin);
hBuiltin.TooltipString = '回到内置 CyberDuck（本机 ID 1–15 关节表）';
mkBtn(pTop,'刷新预览',[0.298 0.18 0.062 0.64],C.panel2,@onForceRedraw);
hImpPose = mkBtn(pTop,'导入姿态',[0.363 0.18 0.062 0.64],C.warn,@onImportPose);
hImpPose.TooltipString = '按本机 ID 1–15 粘贴/读入单帧角度';
ddPreset = uicontrol(pTop,'Style','popupmenu', ...
    'String',{'(当前工程)','home_hold','nod_hello','lean_forward'}, ...
    'Units','normalized','Position',[0.428 0.22 0.088 0.56], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text);
hImpSeq = mkBtn(pTop,'导入动作',[0.520 0.18 0.072 0.64],C.warn,@onImportSequence);
hImpSeq.TooltipString = '导入已导出的 *_joints.csv 或 *_deploy.json，可直接播放并编辑关键帧';
mkBtn(pTop,'加载',[0.596 0.18 0.042 0.64],C.panel2,@onLoadPreset);
mkBtn(pTop,'生成序列',[0.642 0.18 0.070 0.64],C.accent,@onBuild);
mkBtn(pTop,'孪生确认',[0.716 0.18 0.070 0.64],C.good,@onConfirm);
hExport = mkBtn(pTop,'导出',[0.790 0.18 0.068 0.64],C.warn,@onExecute);
hExport.TooltipString = '导出前会提示命名规则，并用资源管理器选择目录与文件名（只写 *_joints.csv）';

%% 左上：预览
% 注意：不要用 uipanel 盖住 axes（panel 会挡在上层导致“看不见”）；
% 也不要把 show 的 Parent 设到 panel 子 axes（R2022a 常画不出来）。
uicontrol(fig,'Style','text', ...
    'String','孪生预览：拖动旋转（大小已锁定，滚轮不缩放）    机体/表格数字：单击选关节 · 滚轮 ±2°', ...
    'Units','normalized','Position',[0.01 0.905 0.50 0.028], ...
    'BackgroundColor',C.bg,'ForegroundColor',C.muted, ...
    'FontSize',9,'HorizontalAlignment','left');
ax = axes('Parent', fig, 'Units', 'normalized', ...
    'Position', [0.01 0.225 0.50 0.675], ...
    'Color', [1 1 1], 'XColor', [0.4 0.4 0.4], 'YColor', [0.4 0.4 0.4], ...
    'ZColor', [0.4 0.4 0.4], 'Box', 'on');

%% 左下：关节配置
pJoint = uipanel(fig,'Units','normalized','Position',[0.01 0.035 0.50 0.180], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text, ...
    'Title',' 关节配置（°) · 本机ID 1–15','FontSize',9,'HighlightColor',C.line,'BorderType','line');

uicontrol(pJoint,'Style','text','String','关节', ...
    'Units','normalized','Position',[0.012 0.62 0.05 0.26], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
ddJoint = uicontrol(pJoint,'Style','popupmenu','String',shortNames, ...
    'Units','normalized','Position',[0.062 0.58 0.20 0.32], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onJointPick,'Value',1);
sldJoint = uicontrol(pJoint,'Style','slider', ...
    'Units','normalized','Position',[0.275 0.66 0.20 0.16], ...
    'Min',jointLimDeg(1,1),'Max',jointLimDeg(1,2),'Value',homeDeg(1), ...
    'BackgroundColor',C.panel2,'Callback',@onJointSlid);
try, addlistener(sldJoint,'ContinuousValueChange',@onJointSliding); catch, end
edtJoint = uicontrol(pJoint,'Style','edit','String',sprintf('%.1f',homeDeg(1)), ...
    'Units','normalized','Position',[0.485 0.58 0.07 0.32], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onJointTyped);
uicontrol(pJoint,'Style','text','String','°', ...
    'Units','normalized','Position',[0.558 0.62 0.02 0.26], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted);
% 开关做成按钮框，点击区域与边框一致（避免复选框热区铺满空白）
chkSym = uicontrol(pJoint,'Style','togglebutton','String','左右对称', ...
    'Value',0,'Units','normalized','Position',[0.59 0.56 0.13 0.36], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'FontSize',9, ...
    'FontWeight','bold','Callback',@onSymmetryToggle);
chkSym.TooltipString = '按下后改一条腿，对侧髋 pitch、膝、踝同号，roll / yaw 取反';
hHome = mkBtn(pJoint,'回零',[0.735 0.56 0.12 0.36],C.accent,@onHomePose);
hHome.TooltipString = '当前关键帧回到轮行收缩默认姿态';
hNew = mkBtn(pJoint,'新建',[0.865 0.56 0.12 0.36],C.good,@onNewMotion);
hNew.TooltipString = '保存当前序列，清空时间轴，新建一帧默认姿态';

uicontrol(pJoint,'Style','text','String','时长', ...
    'Units','normalized','Position',[0.012 0.14 0.05 0.26], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
edtDur = uicontrol(pJoint,'Style','edit','String','0.50', ...
    'Units','normalized','Position',[0.062 0.10 0.08 0.32], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Callback',@onDurationEdit);
uicontrol(pJoint,'Style','text','String','秒', ...
    'Units','normalized','Position',[0.148 0.14 0.03 0.26], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',9,'HorizontalAlignment','left');
lblKfInfo = uicontrol(pJoint,'Style','text','String','KF#1  t=0.00s', ...
    'Units','normalized','Position',[0.185 0.12 0.30 0.28], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.accent,'FontSize',9,'HorizontalAlignment','left');
mkBtn(pJoint,'追加',[0.50 0.08 0.11 0.36],C.panel2,@onAddKf);
mkBtn(pJoint,'复制',[0.62 0.08 0.11 0.36],C.panel2,@onCopyKf);
mkBtn(pJoint,'插入',[0.74 0.08 0.11 0.36],C.panel2,@onInsertKf);
mkBtn(pJoint,'删除',[0.86 0.08 0.12 0.36],C.danger,@onDelKf);

%% 右上：整片序列表
pTable = uipanel(fig,'Units','normalized','Position',[0.52 0.225 0.47 0.705], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text, ...
    'Title',' 关键帧序列表（列序 = 本机 ID 1–15）','FontSize',9,'HighlightColor',C.line,'BorderType','line');

tbl = uitable(pTable,'Units','normalized','Position',[0.015 0.50 0.97 0.40], ...
    'ColumnName',[{'t_s'},shortNames],'ColumnEditable',true(1,nJ+1), ...
    'Data',[0,homeDeg],'RowName','numbered', ...
    'BackgroundColor',[C.panel2; C.panel],'ForegroundColor',C.text,'FontSize',9, ...
    'Tooltip','点关节数字：选中并用滚轮 ±2°（不带动滑动条）；点空白/表头外：滚轮横滑序列视图', ...
    'CellSelectionCallback',@onSelect,'CellEditCallback',@onEdit);
hInv = mkBtn(pTable,'反向选中关节',[0.62 0.915 0.36 0.065],C.warn,@onInvertJoint);
hInv.TooltipString = '把表格里当前选中的那一列，所有关键帧角度取反';

waveChk = uitable(pTable,'Units','normalized','Position',[0.012 0.02 0.26 0.38], ...
    'ColumnName',{'','关节'},'ColumnFormat',{'logical','char'}, ...
    'ColumnEditable',[true false],'ColumnWidth',{28 150}, ...
    'Data',waveCheckRows(shortNames), ...
    'RowName',[],'FontSize',12, ...
    'BackgroundColor',[C.panel2; C.panel],'ForegroundColor',C.text, ...
    'CellEditCallback',@(~,~) redrawWave(), ...
    'CellSelectionCallback',@onWavePick);
waveChk.TooltipString = '勾选显示该关节波形，取消勾选则隐藏';
mkBtn(pTable,'全部隐藏',[0.012 0.405 0.125 0.048],C.panel2,@onWaveHideAll);
hSolo = mkBtn(pTable,'单独显示',[0.145 0.405 0.125 0.048],C.accent,@onWaveSolo);
hSolo.TooltipString = '只显示点中的这一条关节；没点列表时用关键帧表里当前选中的关节';
axWave = axes('Parent',pTable,'Units','normalized','Position',[0.31 0.08 0.67 0.36], ...
    'Color',[0.12 0.13 0.15],'XColor',C.muted,'YColor',C.muted, ...
    'FontSize',10,'Box','on');
title(axWave,'关节波形 (°)','Color',C.text,'FontSize',9);
ylabel(axWave,'度','Color',C.muted);
xlabel(axWave,'t (s)','Color',C.muted);
S.waveHide = [];
S.wavePick = 1;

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
    'BackgroundColor',C.panel2,'ForegroundColor',C.text, ...
    'Enable','inactive');
edtDt.TooltipString = '每个关键帧固定 0.5 秒';
uicontrol(pTl,'Style','text','String','Hz', ...
    'Units','normalized','Position',[0.145 0.70 0.04 0.24], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted,'FontSize',8);
edtFs = uicontrol(pTl,'Style','edit','String','50', ...
    'Units','normalized','Position',[0.185 0.72 0.07 0.22], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text);
ddMethod = uicontrol(pTl,'Style','popupmenu','String',{'linear','pchip','spline'}, ...
    'Units','normalized','Position',[0.265 0.70 0.12 0.26], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'Value',1);
ddMethod.TooltipString = '生成序列固定为均匀线性插值，每段 25 帧';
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
    'Units','normalized','Position',[0.01 0.47 0.52 0.19], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted, ...
    'FontSize',8,'HorizontalAlignment','left');
% 实机下发参数：勾「仅导出」只写部署包；取消勾选时必须填串口
uicontrol(pTl,'Style','text','String','端口', ...
    'Units','normalized','Position',[0.545 0.48 0.045 0.17], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.muted, ...
    'FontSize',8,'HorizontalAlignment','left');
edtPort = uicontrol(pTl,'Style','edit','String','COM3', ...
    'Units','normalized','Position',[0.595 0.46 0.095 0.21], ...
    'BackgroundColor',C.panel2,'ForegroundColor',C.text,'FontSize',8);
chkDry = uicontrol(pTl,'Style','checkbox','String','仅导出 (DryRun)', ...
    'Value',1,'Units','normalized','Position',[0.70 0.46 0.29 0.22], ...
    'BackgroundColor',C.panel,'ForegroundColor',C.text,'FontSize',8);

% 细轨道 axes
axTl = axes('Parent',pTl,'Units','normalized','Position',[0.02 0.04 0.96 0.38], ...
    'Color',C.track,'XColor',C.muted,'YColor','none','YTick',[],'Box','on');
ylim(axTl,[0 1]); xlim(axTl,[0 1]);
hold(axTl,'on');
S.tlPlayhead = plot(axTl,[0 0],[0 1],'-','Color',[1 0.82 0.25], ...
    'LineWidth',1.2,'HitTest','off');
hold(axTl,'off');

%% 启动
cacheJointAxes();
drawnow;
refreshPreview(homeRad,'HOME','full');
syncJointEditor();
redrawTimeline();
updateDurationField();
updateTimelineLimits();
redrawWave();
tryAttachTableWheel();   % 表格上滚轮也能调角（Java uitable 常吞掉 figure 滚轮）
paintSymButton();
commitTimer = timer('ExecutionMode','singleShot','StartDelay',0.07, ...
    'BusyMode','drop','TimerFcn',@(~,~) commitLivePose());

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
        if isfield(limitsRad, jn)
            limR = limitsRad.(jn);
            if iscell(limR), limR = cell2mat(limR); end
            limR = double(limR(:).');
            % continuous 关节可能给的是无穷限位，此时保留 ±180° 兜底
            if numel(limR) >= 2 && all(isfinite(limR(1:2))) && limR(2) > limR(1)
                lim2 = rad2deg(limR(1:2));
            end
        end
        if nargin>=2, lim=lim2(which); else, lim=lim2; end
    end

    function data = tableDataDeg()
        if isfield(S,'liveData') && ~isempty(S.liveData)
            data = S.liveData;
            return;
        end
        data = tbl.Data;
        if iscell(data), data = cell2mat(data); end
    end

    function commitLiveData()
        if ~isfield(S,'liveData') || isempty(S.liveData), return; end
        data = S.liveData;
        S.liveData = [];
        S.updating = true;
        tbl.Data = data;
        S.updating = false;
        S.seq = [];
    end

    function setTableDeg(dataDeg)
        S.liveData = [];
        S.updating = true; tbl.Data = dataDeg; S.updating = false;
        S.seq = [];
        redrawTimeline(); updateTimelineLimits(); updateDurationField();
        redrawWave();
    end

    function redrawWave()
        if ~isgraphics(axWave), return; end
        hide = [];
        try
            d = waveChk.Data;
            for ii = 1:min(nJ, size(d,1))
                on = d{ii,1};
                if ischar(on) || isstring(on)
                    on = strcmpi(char(on),'true') || strcmp(char(on),'1');
                end
                if ~logical(on)
                    hide(end+1) = ii; %#ok<AGROW>
                end
            end
        catch
        end
        cla(axWave);
        hold(axWave,'on');
        data = tableDataDeg();
        tK = data(:,1);
        qK = data(:,2:end);
        tLine = tK;
        qLine = qK;
        if ~isempty(S.seq) && isfield(S.seq,'t') && isfield(S.seq,'q') && ...
                size(S.seq.q,2) == nJ && numel(S.seq.t) >= 2
            tLine = S.seq.t(:);
            qLine = rad2deg(S.seq.q);
        end
        cols = lines(max(nJ,1));
        shown = 0;
        for j = 1:nJ
            if any(hide == j), continue; end
            plot(axWave, tLine, qLine(:,j), '-', 'Color', cols(j,:), 'LineWidth', 1.1);
            if numel(tK) >= 1 && size(qK,2) >= j
                plot(axWave, tK, qK(:,j), 'o', 'Color', cols(j,:), ...
                    'MarkerFaceColor', cols(j,:), 'MarkerSize', 4);
            end
            shown = shown + 1;
        end
        hold(axWave,'off');
        grid(axWave,'on');
        axWave.XColor = C.muted;
        axWave.YColor = C.muted;
        axWave.Color = [0.12 0.13 0.15];
        xlabel(axWave,'t (s)','Color',C.muted);
        ylabel(axWave,'度','Color',C.muted);
        if shown == 0
            title(axWave,'关节波形（已全部隐藏）','Color',C.text,'FontSize',11);
        else
            title(axWave,sprintf('关节波形 (°)  ·  %d 路', shown),'Color',C.text,'FontSize',11);
        end
        yl = ylim(axWave);
        if all(isfinite(yl)) && yl(2) > yl(1)
            ylim(axWave, yl);
        else
            yl = [-1 1];
            ylim(axWave, yl);
        end
        tHead = 0;
        if isfield(S,'playT') && ~isempty(S.playT), tHead = S.playT; end
        hold(axWave,'on');
        S.wavePlayhead = plot(axWave, [tHead tHead], yl, '-', ...
            'Color',[1 0.82 0.25],'LineWidth',1.6,'HitTest','off');
        hold(axWave,'off');
    end

    function moveWavePlayhead(t)
        if ~isfield(S,'wavePlayhead') || ~isgraphics(S.wavePlayhead)
            return;
        end
        set(S.wavePlayhead,'XData',[t t]);
    end

    function onWavePick(~, event)
        if isempty(event.Indices), return; end
        S.wavePick = event.Indices(1, 1);
    end

    function setWaveChecks(flags)
        d = waveChk.Data;
        n = min(numel(flags), size(d, 1));
        for ii = 1:n
            d{ii, 1} = logical(flags(ii));
        end
        waveChk.Data = d;
        redrawWave();
    end

    function onWaveHideAll(~, ~)
        d = waveChk.Data;
        setWaveChecks(false(1, size(d, 1)));
        setStatus('波形已全部隐藏');
    end

    function onWaveSolo(~, ~)
        j = 1;
        if isfield(S, 'wavePick') && ~isempty(S.wavePick) && S.wavePick >= 1 && S.wavePick <= nJ
            j = S.wavePick;
        elseif ~isempty(S.selectedJoint) && S.selectedJoint >= 1 && S.selectedJoint <= nJ
            j = S.selectedJoint;
        end
        flags = false(1, nJ);
        flags(j) = true;
        setWaveChecks(flags);
        setStatus(sprintf('波形只显示 %s', shortNames{j}));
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
        try
            if ~isvalid(ax)
                setStatus('预览坐标轴已失效，请点「刷新预览」');
                return;
            end
            % 拖滑条 / 播放只更新姿态，不重扫网格、不重绑鼠标
            if strcmp(mode,'fast') && S.previewReady
                if fastPose(qRad)
                    return;
                end
            end
            cfg = robotCfg(qRad);
            set(fig, 'CurrentAxes', ax);

            delete(ax.Children);
            S.selArrow = gobjects(0); S.selTip = gobjects(0); S.selPivot = gobjects(0);
            S.markers = gobjects(nJ,1);
            show(S.robot, cfg, 'Parent', ax, 'Frames','off', ...
                'Visuals','on', 'PreservePlot', false);

            view(ax, S.viewAzEl(1), S.viewAzEl(2));
            ax.Color = [1 1 1];
            grid(ax, 'on');
            daspect(ax, [1 1 1]);
            try, axis(ax, 'vis3d'); catch, axis(ax, 'equal'); end

            nP = numel(findall(ax, 'Type', 'patch'));
            if nP == 0
                show(S.robot, cfg, 'Parent', ax, 'Frames','on', ...
                    'Visuals','on', 'PreservePlot', false);
                nP = numel(findall(ax, 'Type', 'patch'));
            end

            if ~S.viewLockReady
                captureViewLock();
            end
            enforceViewLock();

            ensureMarkers();
            updateMarkers(cfg, true);
            highlightSelectedLink();
            title(ax, ttl, 'Color', [0.15 0.16 0.18], 'FontSize', 10, 'Interpreter', 'none');
            drawnow limitrate nocallbacks
            bindPreviewMouse(true);
            S.viewAzEl = ax.View;
            S.previewReady = (nP > 0);
            if nP == 0
                setStatus('预览仍无模型：请点「刷新预览」，并确认 robot/meshes 下有 STL');
            end
        catch ME
            S.previewReady = false;
            setStatus(['预览失败: ' ME.message]);
        end
    end

    function ok = fastPose(qRad)
        % 只挪已有网格。show() 会偷偷改相机，马上按锁定视野拽回来。
        ok = false;
        cfg = robotCfg(qRad);
        try
            show(S.robot, cfg, 'Parent', ax, 'Frames','off', ...
                'Visuals','on', 'PreservePlot', false, 'FastUpdate', true);
        catch
            return;
        end
        enforceViewLock();
        try, set(ax, 'ButtonDownFcn', ''); catch, end
        if ~all(isgraphics(S.markers))
            ensureMarkers();
        end
        % 拖动/滚轮时不重涂全部网格颜色（STL 很多，那是卡顿来源）
        updateMarkers(cfg, false);
        if isempty(fig.WindowButtonMotionFcn)
            fig.WindowButtonDownFcn = @onMouseDown;
            fig.WindowButtonUpFcn = @onMouseUp;
            fig.WindowButtonMotionFcn = @onMouseMove;
            fig.WindowScrollWheelFcn = @onScrollWheel;
        end
        drawnow limitrate nocallbacks
        unclipPreview();
        ok = true;
    end

    function onForceRedraw(~, ~)
        S.previewReady = false;
        S.viewLockReady = false;
        S.axLim = [];
        S.camva = [];
        refreshPreview(rowQRad(S.selectedRow), sprintf('关键帧 #%d', S.selectedRow), 'full');
        setStatus('已强制重绘机器人预览');
    end

    function captureViewLock()
        % 只在首次（或点「刷新预览」）量一次大小。头顶多留一截，避免头被坐标盒切掉。
        try, axis(ax, 'tight'); catch, end
        try, daspect(ax, [1 1 1]); catch, end
        try, axis(ax, 'vis3d'); catch, end
        lim = axis(ax);
        span = 0.4;
        if numel(lim) >= 6 && all(isfinite(lim))
            span = max(lim(2:2:6) - lim(1:2:6));
            pad = 0.14 * max(span, 0.05);
            headroom = 0.42 * max(span, 0.05);
            S.axLim = lim + [-pad pad -pad pad -pad pad];
            S.axLim(6) = S.axLim(6) + headroom;
        else
            S.axLim = [-0.45 0.45 -0.45 0.45 -0.15 0.85];
        end
        try, axis(ax, S.axLim); catch, end
        try, axis(ax, 'vis3d'); catch, end
        try
            ct = camtarget(ax);
            ct(3) = ct(3) + 0.06 * max(span, 0.05);
            camtarget(ax, ct);
            S.camTarget = ct;
        catch
        end
        try, S.camva = camva(ax); catch, S.camva = 14; end
        if ~isfinite(S.camva) || S.camva < 2
            S.camva = 14;
        end
        S.camva = min(40, S.camva * 1.12);
        try, camva(ax, S.camva); catch, end
        S.viewLockReady = true;
        S.userCam = true;
        unclipPreview();
    end

    function unclipPreview()
        % 网格不要被坐标轴盒子切出平面
        try, set(ax, 'Clipping', 'off'); catch, end
        try
            set(findall(ax, 'Type', 'patch'), 'Clipping', 'off');
        catch
        end
    end

    function enforceViewLock()
        if ~S.viewLockReady, return; end
        try, daspect(ax, [1 1 1]); catch, end
        try, view(ax, S.viewAzEl(1), S.viewAzEl(2)); catch, end
        % axis() 会把 camva 重置成“刚好塞进盒子”，必须在它之后再写回锁定视角
        try
            if ~isempty(S.axLim) && all(isfinite(S.axLim(:)))
                axis(ax, S.axLim);
            end
        catch
        end
        try, axis(ax, 'vis3d'); catch, end
        try
            if ~isempty(S.camva) && isfinite(S.camva)
                camva(ax, S.camva);
            end
        catch
        end
        try, zoom(ax, 'off'); catch, end
        unclipPreview();
        if ~isempty(S.camTarget)
            try, camtarget(ax, S.camTarget); catch, end
        end
    end

    function cam = grabCamera()
        cam = struct('view', ax.View, 'va', [], 'target', [], 'up', []);
        try, cam.va = camva(ax); catch, end
        try, cam.target = camtarget(ax); catch, end
        try, cam.up = camup(ax); catch, end
    end

    function restoreCamera(cam)
        if nargin<1 || isempty(cam), return; end
        try
            if ~isempty(cam.target), camtarget(ax, cam.target); end
        catch
        end
        try
            if ~isempty(cam.up), camup(ax, cam.up); end
        catch
        end
        try, view(ax, cam.view(1), cam.view(2)); catch, end
        try
            if ~isempty(cam.va) && isfinite(cam.va)
                camva(ax, min(max(cam.va, 2), 75));
            end
        catch
        end
    end

    function restoreStoredCamera()
        if ~S.userCam, return; end
        restoreCamera(struct('view', S.viewAzEl, 'va', S.camva, ...
            'target', S.camTarget, 'up', S.camUp));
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

%% ===== 机器人来源：导入外部 URDF / 回到内置 =====
    function cfg = robotCfg(q)
        % 内置：q 为本机 ID 顺序，applyConfig 会重排并展开滚轮 mimic
        % 导入：按关节名直接映射
        cfg = cyberduck.applyConfig(S.robot, q, order);
    end

    function onImportUrdf(~,~)
        [f, p] = uigetfile({'*.urdf;*.URDF;*.xml','URDF 文件 (*.urdf, *.xml)'; ...
                            '*.*','所有文件'}, '选择机器人 URDF');
        if isequal(f, 0)
            return;
        end
        urdfPath = fullfile(p, f);
        setStatus(sprintf('正在导入 %s …', f)); drawnow;
        try
            [robotNew, o, lk, lim, nm] = loadUrdfRobot(urdfPath);
            if isempty(o)
                errordlg('这个 URDF 里没有可驱动的转动关节（revolute / continuous）。','导入失败');
                return;
            end
            applyRobot(robotNew, o, lk, lim, nm, urdfPath, zeros(1, numel(o)));
            setStatus(sprintf('已导入 %s：%d 个转动关节，可逐个编辑角度', nm, numel(o)));
        catch ME
            setStatus(['导入失败: ' ME.message]);
            errordlg(ME.message, 'URDF 导入失败');
        end
    end

    function onResetBuiltin(~,~)
        if ~S.imported
            setStatus('当前已是内置 CyberDuck（本机 ID 1–15）');
            return;
        end
        catB = cyberduck.loadCatalog();
        o = catB.machine_joint_order;
        lk = cell(1, numel(o));
        for k = 1:numel(o), lk{k} = regexprep(o{k}, '_joint$', '_link'); end
        robotB = cyberduck.buildRigidBodyTree();
        q0 = cyberduck.qFromMap(catB.home_joint_pos, o);
        applyRobot(robotB, o, lk, catB.limits_rad, 'CyberDuck_V2', '', q0, catB.machine_joint_labels);
        setStatus('已回到内置 CyberDuck（本机 ID 1–15）');
    end

    function applyRobot(robotNew, o, lk, lim, robotName, urdfPath, q0, labels)
        % 把编辑器整体切到新机器人：关节名单 / 限位 / 表格 / 滑条 / 预览
        if nargin < 8, labels = {}; end
        o = cellstr(string(o(:)'));
        nNew = numel(o);
        assert(nNew > 0, '该机器人没有可用关节');
        assert(numel(lk) == nNew && numel(q0) == nNew, '关节/连杆/初始姿态数量不一致');

        try, delete(S.markers(isgraphics(S.markers))); catch, end
        clearSelectionArrow();
        try, delete(ax.Children); catch, end

        order = o; nJ = nNew; limitsRad = lim;
        if isempty(urdfPath) && ~isempty(labels)
            shortNames = idJointNames(order, labels);
        else
            shortNames = shortenJointNames(order);
        end

        S.robot = robotNew; S.order = order; S.linkNames = lk;
        S.jointPos = zeros(nJ, 3); S.markers = gobjects(nJ, 1);
        S.imported = ~isempty(urdfPath);
        S.urdfPath = urdfPath; S.robotName = robotName;
        S.selectedJoint = 1; S.selectedRow = 1;
        S.seq = []; S.fingerprint = ''; S.previewReady = false;
        S.axLim = []; S.camva = []; S.viewAzEl = [135 22];
        S.viewLockReady = false;
        S.camTarget = []; S.camUp = []; S.userCam = false;
        S.liveData = [];
        cacheJointAxes();

        ddJoint.String = shortNames; ddJoint.Value = 1;
        tbl.ColumnName = [{'t_s'}, shortNames];
        tbl.ColumnEditable = true(1, nJ + 1);
        tbl.Data = [0, rad2deg(q0(:)')];
        waveChk.Data = waveCheckRows(shortNames);
        if isempty(urdfPath)
            pJoint.Title = sprintf(' 关节配置（°) · %s · 本机ID', robotName);
        else
            pJoint.Title = sprintf(' 关节配置（°) · %s', robotName);
        end

        showRow(1);
        updateTimelineLimits();
        tryAttachTableWheel();
    end

    function clearSelectionArrow()
        % 清掉画面上所有"选中关节"黄箭头。
        % 关键：按 Tag 在整条 axes 里扫，而不是只 delete 记住的那个句柄。
        % show()/全量重绘/句柄失效都可能让 S.selArrow 与 axes 中的实际对象脱钩，
        % 一旦脱钩，旧箭头就留在画面里；每换一次关节再加一根，就越积越多。
        try
            stale = findall(ax, 'Tag', 'selArrow');
            if ~isempty(stale)
                delete(stale);
            end
        catch
        end
        S.selArrow = gobjects(0);
        S.selTip = gobjects(0);
        S.selPivot = gobjects(0);
    end

    function ensureMarkers()
        % 只补缺失的关节点。不要在这里清关节轴，否则每次刷新轴都会消失。
        miss = ~isgraphics(S.markers);
        if ~any(miss)
            return;
        end
        hold(ax,'on');
        for j = find(miss(:)).'
            jj = j;
            S.markers(j)=plot3(ax,0,0,0,'o','MarkerSize',11, ...
                'MarkerFaceColor',[0.2 0.55 0.85],'MarkerEdgeColor',[0.1 0.1 0.1], ...
                'LineWidth',1.0, ...
                'PickableParts','all','HitTest','on','Tag',sprintf('jm%d',j), ...
                'ButtonDownFcn',@(~,~) onMarkerDown(jj));
        end
        hold(ax,'off');
    end

    function updateMarkers(cfg, doPaint)
        if nargin<2, doPaint = true; end
        for j=1:nJ
            try
                T=getTransform(S.robot,cfg,S.linkNames{j}); pt=T(1:3,4).';
            catch
                pt=[nan nan nan];
            end
            S.jointPos(j,:)=pt;
            if ~isgraphics(S.markers(j)), continue; end
            set(S.markers(j),'XData',pt(1),'YData',pt(2),'ZData',pt(3));
            if doPaint, paintJointMarker(j); end
        end
        drawSelectionArrow(cfg);
    end

    function [pt, adir] = selectedAxisPose(cfg)
        % 关节轴用 URDF 的 JointAxis，再变到世界坐标。
        % 膝 / 髋 pitch 绕 Y，不能再用连杆 Z，否则轴会埋进腿里。
        pt = []; adir = [0 1 0];
        j = S.selectedJoint;
        if j<1 || j>nJ, return; end
        pt = S.jointPos(j,:);
        if any(~isfinite(pt)), pt = []; return; end
        al = [0 1 0];
        if size(S.axisLocal,1) >= j && norm(S.axisLocal(j,:)) > 1e-6
            al = S.axisLocal(j,:);
        end
        try
            T = getTransform(S.robot, cfg, S.linkNames{j});
            adir = (T(1:3,1:3) * al(:)).';
            nrm = norm(adir);
            if nrm < 1e-8, adir = [0 1 0]; else, adir = adir / nrm; end
        catch
            adir = al;
        end
    end

    function drawSelectionArrow(cfg)
        [pt, adir] = selectedAxisPose(cfg);
        if isempty(pt), return; end
        a = pt - adir * 0.025;
        b = pt + adir * 0.085;
        if ~isgraphics(S.selArrow)
            hold(ax,'on');
            S.selArrow = line(ax, [a(1) b(1)], [a(2) b(2)], [a(3) b(3)], ...
                'Color',[1 0.78 0.05], 'LineWidth', 5, 'Clipping','off', ...
                'Tag','selArrow', 'HitTest','on', 'PickableParts','visible', ...
                'ButtonDownFcn',@onAxisDown);
            S.selPivot = plot3(ax, pt(1), pt(2), pt(3), 'o', ...
                'MarkerSize', 12, 'MarkerFaceColor',[1 0.78 0.05], ...
                'MarkerEdgeColor',[0.25 0.15 0], 'LineWidth', 1, ...
                'Tag','selArrow', 'HitTest','on', 'ButtonDownFcn',@onAxisDown);
            S.selTip = plot3(ax, b(1), b(2), b(3), 'o', ...
                'MarkerSize', 8, 'MarkerFaceColor',[1 0.92 0.35], ...
                'MarkerEdgeColor',[0.25 0.15 0], 'LineWidth', 1, ...
                'Tag','selArrow', 'HitTest','on', 'ButtonDownFcn',@onAxisDown);
            hold(ax,'off');
        else
            set(S.selArrow, 'XData',[a(1) b(1)], 'YData',[a(2) b(2)], 'ZData',[a(3) b(3)]);
            if isgraphics(S.selPivot)
                set(S.selPivot, 'XData',pt(1), 'YData',pt(2), 'ZData',pt(3));
            end
            if isgraphics(S.selTip)
                set(S.selTip, 'XData',b(1), 'YData',b(2), 'ZData',b(3));
            end
        end
    end

    function cacheJointAxes()
        S.axisLocal = zeros(nJ, 3);
        for j = 1:nJ
            al = axisGuess(order{j});
            try
                b = getBody(S.robot, S.linkNames{j});
                ja = double(b.Joint.JointAxis(:)).';
                if numel(ja)==3 && all(isfinite(ja)) && norm(ja) > 1e-6
                    al = ja / norm(ja);
                end
            catch
            end
            S.axisLocal(j,:) = al;
        end
    end

    function al = axisGuess(name)
        if contains(name,'yaw')
            al = [0 0 1];
        elseif contains(name,'hip_roll') || contains(name,'head_roll')
            al = [1 0 0];
        else
            al = [0 1 0];
        end
    end

    function highlightOnly()
        for j=1:nJ
            paintJointMarker(j);
        end
        try
            cfg = robotCfg(rowQRad(S.selectedRow));
            drawSelectionArrow(cfg);
        catch
        end
        highlightSelectedLink();
    end

    function highlightSelectedLink()
        % 选中关节对应的那一截连杆：半透明着色，便于区分膝和大腿
        try
            patches = findall(ax, 'Type', 'patch');
        catch
            return;
        end
        if isempty(patches), return; end
        labelPatchJoints(patches);
        jSel = S.selectedJoint;
        hiC = [0.95 0.46 0.12];
        for i = 1:numel(patches)
            p = patches(i);
            try
                if ~isappdata(p, 'cdOrigFace')
                    setappdata(p, 'cdOrigFace', get(p, 'FaceColor'));
                    setappdata(p, 'cdOrigAlpha', get(p, 'FaceAlpha'));
                end
                j = [];
                if isappdata(p, 'cdJoint'), j = getappdata(p, 'cdJoint'); end
                if isnumeric(j) && isequal(j, jSel)
                    set(p, 'FaceColor', hiC, 'FaceAlpha', 0.5);
                else
                    set(p, 'FaceColor', getappdata(p, 'cdOrigFace'), ...
                        'FaceAlpha', getappdata(p, 'cdOrigAlpha'));
                end
            catch
            end
        end
    end

    function labelPatchJoints(patches)
        % 每块网格只归一次类：优先用连杆名，没有名字就看它落在哪一段骨头上
        need = false;
        for i = 1:numel(patches)
            if ~isappdata(patches(i), 'cdJoint')
                need = true; break;
            end
        end
        if ~need, return; end
        segs = linkSegments();
        for i = 1:numel(patches)
            p = patches(i);
            if isappdata(p, 'cdJoint'), continue; end
            j = [];
            try
                nm = '';
                if isappdata(p, 'cdBody'), nm = getappdata(p, 'cdBody'); end
                if ~(ischar(nm) && ~isempty(nm)), nm = resolveLinkName(p); end
                j = linkNameToJointIdx(nm);
            catch
            end
            if isempty(j)
                j = jointBySegment(p, segs);
            end
            if isempty(j), j = 0; end
            setappdata(p, 'cdJoint', j);
        end
    end

    function segs = linkSegments()
        % 每行 [ax ay az bx by bz]：该关节驱动的连杆，从关节原点到子连杆原点
        segs = nan(nJ, 6);
        cfg = robotCfg(rowQRad(S.selectedRow));
        for j = 1:nJ
            a = S.jointPos(j, :);
            if any(~isfinite(a))
                try
                    T = getTransform(S.robot, cfg, S.linkNames{j});
                    a = T(1:3, 4).';
                catch
                    a = [0 0 0];
                end
            end
            b = childLinkPoint(j, cfg);
            if isempty(b) || norm(b - a) < 1e-4
                try
                    T = getTransform(S.robot, cfg, S.linkNames{j});
                    b = a + 0.04 * T(1:3, 3).';
                catch
                    b = a + [0 0 -0.04];
                end
            end
            segs(j, :) = [a, b];
        end
    end

    function b = childLinkPoint(j, cfg)
        b = [];
        try
            parentName = S.linkNames{j};
        catch
            return;
        end
        bodies = S.robot.Bodies;
        acc = zeros(0, 3);
        for i = 1:numel(bodies)
            try
                par = bodies{i}.Parent;
                if isempty(par) || ~strcmp(par.Name, parentName), continue; end
                T = getTransform(S.robot, cfg, bodies{i}.Name);
                acc(end+1, :) = T(1:3, 4).'; %#ok<AGROW>
            catch
            end
        end
        if ~isempty(acc)
            b = mean(acc, 1);
        end
    end

    function j = jointBySegment(p, segs)
        j = [];
        try
            V = p.Vertices;
            if isempty(V), return; end
            n = size(V, 1);
            if n > 100
                V = V(round(linspace(1, n, 100)), :);
            end
            best = inf; jj = 0;
            for k = 1:size(segs, 1)
                if any(~isfinite(segs(k, :))), continue; end
                d = meanPointSegment(V, segs(k, 1:3), segs(k, 4:6));
                if d < best
                    best = d; jj = k;
                end
            end
            if jj > 0 && best < 0.08
                j = jj;
            end
        catch
        end
    end

    function d = meanPointSegment(V, a, b)
        ab = b - a;
        L2 = sum(ab .^ 2);
        if L2 < 1e-12
            d = mean(sqrt(sum((V - a) .^ 2, 2)));
            return;
        end
        t = (V - a) * ab(:) / L2;
        t = min(max(t, 0), 1);
        proj = a + t .* ab;
        d = mean(sqrt(sum((V - proj) .^ 2, 2)));
    end

    function paintJointMarker(j)
        if j<1 || j>numel(S.markers) || ~isgraphics(S.markers(j)), return; end
        pair = [];
        if symmetryEnabled()
            pair = mirrorJoint(S.selectedJoint);
        end
        if j==S.selectedJoint
            set(S.markers(j),'MarkerFaceColor',[1 0.45 0.15],'MarkerSize',15, ...
                'MarkerEdgeColor',[1 0.85 0.2],'LineWidth',1.6);
        elseif ~isempty(pair) && j==pair
            set(S.markers(j),'MarkerFaceColor',[0.30 0.72 0.48],'MarkerSize',13, ...
                'MarkerEdgeColor',[0.75 0.95 0.80],'LineWidth',1.4);
        else
            set(S.markers(j),'MarkerFaceColor',[0.2 0.55 0.85],'MarkerSize',11, ...
                'MarkerEdgeColor',[0.1 0.1 0.1],'LineWidth',1.0);
        end
    end

    function rememberPatchBodies()
        % 记下 show() 标在网格上的连杆名。选关节时用命中点，不再用整块网格的中心。
        try
            patches = findall(ax, 'Type', 'patch');
        catch
            return;
        end
        for i = 1:numel(patches)
            p = patches(i);
            try
                prev = getappdata(p, 'cdBody');
                if ischar(prev) && ~isempty(prev), continue; end
                name = resolveLinkName(p);
                if ~isempty(name)
                    setappdata(p, 'cdBody', name);
                end
            catch
            end
        end
    end

    function disarmToolboxClicks()
        % 清掉 show() 的机体点击回调，鼠标交回窗口：左键才能区分“单击选关节”和“拖动旋转”
        try
            patches = findall(ax, 'Type', 'patch');
            if isempty(patches), return; end
            set(patches, 'ButtonDownFcn', '');
            set(patches, 'HitTest', 'on', 'PickableParts', 'visible');
        catch
        end
        % 空白画框的点击落到窗口，才能拖动旋转（缩放/平移已锁定关闭）
        try, set(ax, 'ButtonDownFcn', ''); catch, end
    end

    function bindPreviewMouse(doPurge)
        % 关掉工具箱交互，夺回窗口鼠标。doPurge 时清掉黄条和关节轴圆柱
        if nargin<1, doPurge = true; end
        try, rotate3d(fig,'off'); catch, end
        try, zoom(fig,'off'); catch, end
        try, pan(fig,'off'); catch, end
        try, datacursormode(fig,'off'); catch, end
        fig.WindowButtonDownFcn = @onMouseDown;
        fig.WindowButtonUpFcn = @onMouseUp;
        fig.WindowButtonMotionFcn = @onMouseMove;
        fig.WindowScrollWheelFcn = @onScrollWheel;
        if doPurge
            purgeToolboxChrome();
        end
        rememberPatchBodies();
        disarmToolboxClicks();
    end

    function purgeToolboxChrome()
        try
            hs = findall(fig);
        catch
            return;
        end
        for k = 1:numel(hs)
            h = hs(k);
            if ~isgraphics(h) || h==fig || h==ax || h==axTl, continue; end
            typ = '';
            try, typ = get(h,'Type'); catch, continue; end
            % 关节轴和关节点标记一律保留（轴线是黄色，不能按“黄的就删”处理）
            if isProtectedGraphic(h)
                continue;
            end
            if any(strcmp(typ, {'uicontrol','uipanel','uibuttongroup'}))
                if isToolboxBanner(h)
                    removeBanner(h);
                end
                continue;
            end
            if any(strcmp(typ, {'textbox','textboxshape','textarrow'}))
                try, delete(h); catch, end
                continue;
            end
            if ~isInAxes(h, ax), continue; end
            if strcmp(typ,'surface')
                try, delete(h); catch, end
                continue;
            end
            if strcmp(typ,'patch') && isYellowHighlight(h)
                try, delete(h); catch, end
                continue;
            end
            if strcmp(typ,'line') && isYellowHighlight(h)
                try, delete(h); catch, end
                continue;
            end
            % 丢掉标签的旧选中箭头（正常的那根 Tag=selArrow，上面已经留住）
            if strcmp(typ,'quiver')
                try, delete(h); catch, end
            end
        end
    end

    function tf = isProtectedGraphic(h)
        tf = false;
        o = h;
        for n = 1:8
            if ~isgraphics(o), return; end
            tg = '';
            try, tg = char(get(o,'Tag')); catch, end
            if strcmp(tg,'selArrow')
                tf = true; return;
            end
            if ~isempty(regexp(tg, '^jm\d+$', 'once'))
                typ = '';
                try, typ = get(o,'Type'); catch, end
                if any(strcmp(typ, {'line','scatter'}))
                    tf = true; return;
                end
            end
            try, o = get(o,'Parent'); catch, return; end
        end
    end

    function tf = isOurPreviewGraphic(h)
        tf = false;
        o = h;
        for n = 1:8
            if ~isgraphics(o), return; end
            tg = '';
            try, tg = char(get(o,'Tag')); catch, end
            if strcmp(tg,'selArrow') || (numel(tg)>=2 && strcmp(tg(1:2),'jm'))
                tf = true; return;
            end
            try
                o = get(o,'Parent');
            catch
                return;
            end
        end
    end

    function tf = isToolboxResidue(h, typ)
        % 关节轴高亮是 surface，或很小的黄 patch/line。机体网格面数大，不会被当成残留
        tf = strcmp(typ,'surface') || (any(strcmp(typ, {'patch','line'})) && isYellowHighlight(h));
    end

    function tf = isToolboxBanner(h)
        tf = false;
        s = '';
        try, s = get(h,'String'); catch, end
        try
            if iscell(s), s = strjoin(string(s), ' '); end
            if isstring(s), s = char(s); end
        catch
            s = '';
        end
        if ischar(s) && (contains(s,'Body Name') || contains(s,'Body Index') || contains(s,'Joint Type'))
            tf = true; return;
        end
        try
            if get(h,'Parent')==fig && isYellowColor(get(h,'BackgroundColor'))
                tf = true;
            end
        catch
        end
    end

    function removeBanner(h)
        parent = [];
        try, parent = get(h,'Parent'); catch, end
        try, delete(h); catch, end
        try
            if isgraphics(parent) && parent~=fig && strcmp(get(parent,'Type'),'uipanel')
                kids = allchild(parent);
                if isempty(kids) || all(~isgraphics(kids))
                    delete(parent);
                end
            end
        catch
        end
    end

    function tf = isInAxes(h, axh)
        tf = false;
        o = h;
        for n = 1:12
            if ~isgraphics(o), return; end
            if o==axh, tf = true; return; end
            try, o = get(o,'Parent'); catch, return; end
        end
    end

    function tf = isYellowHighlight(h)
        % 工具箱关节轴是小黄圆柱；机体网格面数大得多，不能误删
        tf = false;
        if ~isYellowPaint(h), return; end
        nV = 0;
        try
            v = get(h,'Vertices');
            if ~isempty(v), nV = size(v,1); end
        catch
        end
        try
            xd = get(h,'XData');
            if ~isempty(xd), nV = max(nV, numel(xd)); end
        catch
        end
        tf = nV < 800;
    end

    function tf = isYellowPaint(h)
        tf = isYellowSpec(tryGet(h,'FaceColor')) || isYellowSpec(tryGet(h,'Color'));
    end

    function v = tryGet(h, prop)
        v = [];
        try, v = get(h, prop); catch, end
    end

    function tf = isYellowSpec(c)
        tf = false;
        if ischar(c) || isstring(c)
            tf = any(strcmpi(strtrim(char(c)), {'y','yellow'}));
            return;
        end
        tf = isYellowColor(c);
    end

    function tf = isYellowColor(c)
        tf = isnumeric(c) && numel(c)==3 && all(isfinite(c)) ...
            && c(1)>0.85 && c(2)>0.75 && c(3)<0.45;
    end

    function onMarkerDown(jIdx)
        sel = fig.SelectionType;
        if strcmp(sel,'alt') || strcmp(sel,'extend')
            beginOrbit();
            return;
        end
        selectJointForEdit(jIdx);
    end

    function onBodyDown(jIdx)
        sel = fig.SelectionType;
        if strcmp(sel,'alt') || strcmp(sel,'extend')
            beginOrbit();
            return;
        end
        if strcmp(sel,'normal')
            selectJointForEdit(jIdx);
        end
    end

    function beginOrbit(cp)
        if nargin<1 || isempty(cp)
            cp = get(fig,'CurrentPoint');
        end
        S.orbiting = true;
        S.orbitLast = cp;
        fig.WindowButtonMotionFcn = @onMouseMove;
        fig.WindowButtonUpFcn = @onMouseUp;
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
        moveWavePlayhead(t);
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

        % ---- 三维视图：只可拖动旋转（大小锁定，禁止平移/滚轮缩放） ----
        if ~isOverAxes(cp, ax), return; end
        if strcmp(sel,'alt') || strcmp(sel,'extend')
            % 右键 / 中键也只旋转，不平移、不缩放
            beginOrbit(cp); return;
        end
        if strcmp(sel,'normal')
            S.viewPending = true;
            S.viewDownPt = cp;
            S.orbitLast = cp;
            S.didDrag = false;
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
                    % 关键帧时长固定 0.5 秒，拖右缘不改时间
                    return;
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

        cp = get(fig,'CurrentPoint');

        if S.jointDragging
            if isempty(S.jointDragX), S.jointDragX = cp; end
            dx = cp(1) - S.jointDragX(1);
            if abs(dx) > 2, S.didDrag = true; end
            v = S.jointDragAng + dx * 0.40; % 约 0.4°/像素，比滑条省事
            lim = jointLimDeg(S.selectedJoint);
            v = min(max(v, lim(1)), lim(2));
            setSliderQuiet(v);
            applyJointValueDeg(v, true, false);
            return;
        end

        % 平移已禁用：视图大小锁定，只允许旋转
        if S.panning
            S.panning = false;
            beginOrbit(cp);
        end

        if S.viewPending && ~S.orbiting
            if norm(cp - S.viewDownPt) >= 4
                S.orbiting = true;
                S.viewPending = false;
                S.didDrag = true;
                S.orbitLast = cp;
            else
                return;
            end
        end

        if ~S.orbiting || isempty(S.orbitLast), return; end
        d = cp - S.orbitLast; S.orbitLast = cp;
        azel = ax.View;
        azel(1)=azel(1)-d(1)*0.35; azel(2)=min(max(azel(2)-d(2)*0.35,-89),89);
        view(ax, azel(1), azel(2));
        S.viewAzEl = azel;
        drawnow limitrate nocallbacks
    end

    function onMouseUp(~,~)
        if ~isempty(S.tlDrag)
            was = S.tlDrag;
            S.tlDrag=''; S.tlDragIdx=0;
            if strcmp(was,'edgeR')
                redrawTimeline(); updateDurationField(); updateTimelineLimits();
                setStatus('每个关键帧固定 0.50 秒');
            end
        end
        wasJoint = S.jointDragging;
        wasClick = S.viewPending && ~S.didDrag;
        wasView = S.orbiting || S.panning || S.didDrag;
        S.jointDragging = false;
        S.viewPending = false;
        S.orbiting = false;
        S.panning = false;
        S.orbitLast = [];
        if wasJoint
            commitLiveData();
            updateDurationField();
            refreshPreview(rowQRad(S.selectedRow), sprintf('关键帧 #%d', S.selectedRow), 'fast');
        end
        if wasClick && pointerOnRobot()
            jIdx = jointAtPointer();
            if ~isempty(jIdx)
                selectJointForEdit(jIdx);
            end
        elseif wasView
            rememberCamera();
        end
    end

    function rememberCamera()
        % 只记方位角。大小用首次锁定值，axis() 放在 camva 之前，避免越转越大/越小。
        S.userCam = true;
        try, S.viewAzEl = ax.View; catch, end
        enforceViewLock();
    end

    function tf = pointerOnRobot()
        % 点在机体网格、关节点或黄轴上。画框空白、网格线都不算。
        tf = false;
        obj = [];
        try, obj = hittest(fig); catch, return; end
        o = obj;
        for k = 1:12
            if ~isgraphics(o) || o==fig, return; end
            if o==ax, return; end
            typ = '';
            tg = '';
            try, typ = get(o,'Type'); catch, end
            try, tg = char(get(o,'Tag')); catch, end
            if strcmp(typ,'patch')
                tf = true; return;
            end
            if strcmp(tg,'selArrow') || ~isempty(regexp(tg, '^jm\d+$', 'once'))
                tf = true; return;
            end
            try, o = get(o,'Parent'); catch, return; end
        end
    end

    function onScrollWheel(~, evt)
        if S.playing, return; end
        cp = get(fig,'CurrentPoint');
        overAx = isOverAxes(cp, ax);
        overJoint = isOverPanel(cp, pJoint);
        overTable = isOverPanel(cp, pTable);
        if ~overAx && ~overJoint && ~overTable, return; end
        cnt = 0;
        try, cnt = double(evt.VerticalScrollCount); catch, return; end
        if cnt == 0, return; end
        % 表格：选中关节数字（蓝格）时滚轮改角度并刷新左侧预览；空白才横滑
        if overTable
            if S.tableJointArmed || tableJointColumnSelected()
                nudgeSelectedJointDeg(2 * cnt);
            end
            return;
        end
        % 孪生预览：视图大小锁定，滚轮一律不缩放（空白处直接忽略）
        if overAx && ~pointerOnRobot()
            return;
        end
        % 机体 / 关节配置：±2° 调角
        nudgeSelectedJointDeg(2 * cnt);
    end

    function tf = tableJointColumnSelected()
        % 蓝格在关节列（不是 t_s）时，滚轮应改角度
        tf = false;
        try
            if ~isempty(S.jTable)
                c = double(S.jTable.getSelectedColumn()); % 0 = t_s
                r = double(S.jTable.getSelectedRow());
                if c >= 1 && c <= nJ && r >= 0
                    S.selectedJoint = c;
                    S.selectedRow = r + 1;
                    S.tableJointArmed = true;
                    tf = true;
                    return;
                end
            end
        catch
        end
        tf = S.tableJointArmed && S.selectedJoint >= 1 && S.selectedJoint <= nJ;
    end

    function nudgeSelectedJointDeg(deltaDeg)
        if S.updating || S.playing, return; end
        if isempty(S.selectedJoint) || S.selectedJoint < 1 || S.selectedJoint > nJ
            return;
        end
        v = get(sldJoint,'Value') + deltaDeg;
        lim = jointLimDeg(S.selectedJoint);
        v = min(max(v, lim(1)), lim(2));
        setSliderQuiet(v);
        % 滚轮过程不整表重写（那是卡顿源），只改预览；松手后由定时器写回表格
        applyJointValueDeg(v, true, false);
        scheduleCommitPose();
    end

    function scheduleCommitPose()
        try
            stop(commitTimer);
            start(commitTimer);
        catch
            commitLivePose();
        end
    end

    function commitLivePose()
        if ~isfield(S,'liveData') || isempty(S.liveData), return; end
        data = S.liveData;
        S.liveData = [];
        S.updating = true;
        try, tbl.Data = data; catch, end
        S.updating = false;
        S.seq = [];
        updateDurationField();
        redrawWave();
    end

    function setTableJointArmed(tf)
        S.tableJointArmed = logical(tf);
        % 选中关节时彻底关掉 JScrollPane 滚轮，避免横滑条跟着跑
        try
            if ~isempty(S.jScroll)
                S.jScroll.setWheelScrollingEnabled(~S.tableJointArmed);
            end
        catch
        end
    end

    function tryAttachTableWheel()
        % 接管 uitable 滚轮：选中关节→改角度且禁止横滑；空白→只横滑序列视图
        try
            drawnow;
            [jTable, jScroll] = findJavaJTable(fig);
            if isempty(jTable), return; end
            S.jTable = jTable;
            S.jScroll = jScroll;
            if ~isempty(jScroll)
                jScroll.setWheelScrollingEnabled(false); % 默认禁用，由我们决定何时横滑
            end
            hh = handle(jTable, 'CallbackProperties');
            set(hh, 'MouseWheelMovedCallback', @onJavaTableWheel);
            set(hh, 'MousePressedCallback', @onJavaTablePressed);
            setTableJointArmed(false);
        catch
        end
    end

    function onJavaTableWheel(~, jEvt)
        try
            rot = double(jEvt.getWheelRotation());
        catch
            return;
        end
        if rot == 0, return; end
        try, jEvt.consume(); catch, end   % 阻止默认滚动条行为
        if S.tableJointArmed || tableJointColumnSelected()
            nudgeSelectedJointDeg(2 * rot);
            return;
        end
        % 空白处：手动横滑序列视图
        try
            if isempty(S.jScroll), return; end
            bar = S.jScroll.getHorizontalScrollBar();
            step = max(24, double(bar.getUnitIncrement()));
            bar.setValue(double(bar.getValue()) + rot * step * 3);
        catch
        end
    end

    function onJavaTablePressed(~, jEvt)
        % 点在无单元格的空白区 → 解除关节武装，滚轮改为横滑视图
        try
            pt = jEvt.getPoint();
            r = double(S.jTable.rowAtPoint(pt));
            c = double(S.jTable.columnAtPoint(pt));
            if r < 0 || c < 0
                setTableJointArmed(false);
                setStatus('序列视图：滚轮可左右滑动；点关节数字后滚轮改角度');
            end
        catch
        end
    end

    function setSliderQuiet(v)
        S.updating = true;
        beep off
        try
            lo = get(sldJoint,'Min'); hi = get(sldJoint,'Max');
            if v < lo || v > hi
                set(sldJoint,'Min', min(lo, v), 'Max', max(hi, v));
            end
            set(sldJoint,'Value', v);
        catch
        end
        S.updating = false;
    end

    function onAxisDown(~,~)
        % 黄轴上：左键拖改角度；右键只旋转视图（禁止平移/缩放）
        if strcmp(fig.SelectionType,'alt') || strcmp(fig.SelectionType,'extend')
            beginOrbit(get(fig,'CurrentPoint'));
            return;
        end
        S.jointDragging = true;
        S.didDrag = false;
        S.jointDragX = get(fig,'CurrentPoint');
        S.jointDragAng = get(sldJoint,'Value');
        fig.WindowButtonMotionFcn = @onMouseMove;
        fig.WindowButtonUpFcn = @onMouseUp;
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

    function jIdx = jointAtPointer()
        % 用点击处的网格表面点选最近关节。
        % 膝关节在大腿网格下缘：整块网格中心会落到髋 pitch，命中点则更靠近膝。
        jIdx = [];
        obj = [];
        try, obj = hittest(fig); catch, return; end
        if ~isgraphics(obj), return; end
        jMark = parseJointMarkerTag(obj);
        if ~isempty(jMark)
            jIdx = jMark; return;
        end
        patchHit = [];
        o = obj;
        for k = 1:10
            if ~isgraphics(o), break; end
            jMark = parseJointMarkerTag(o);
            if ~isempty(jMark)
                typ = '';
                try, typ = get(o,'Type'); catch, end
                if any(strcmp(typ, {'line','scatter'}))
                    jIdx = jMark; return;
                end
            end
            try
                if strcmp(get(o,'Type'), 'patch')
                    patchHit = o; break;
                end
            catch
            end
            try, o = get(o,'Parent'); catch, break; end
        end
        if ~isgraphics(patchHit)
            jIdx = nearestJointFromClick();
            return;
        end
        pt = frontPointOnPatch(patchHit);
        jNear = nearestJointToPoint(pt);
        jBody = [];
        try
            nm = getappdata(patchHit, 'cdBody');
            if ~(ischar(nm) && ~isempty(nm))
                nm = resolveLinkName(patchHit);
            end
            jBody = linkNameToJointIdx(nm);
        catch
        end
        jIdx = preferKnee(jNear, jBody, pt);
        if isempty(jIdx)
            jIdx = nearestJointFromClick();
        end
    end

    function pt = frontPointOnPatch(p)
        % 射线和三角面的第一个交点。用顶点中心会把膝关节判成髋或踝。
        pt = [];
        try
            V = double(p.Vertices);
            if isempty(V), return; end
            cp = get(ax,'CurrentPoint');
            p0 = cp(1,1:3); p1 = cp(2,1:3);
            dir = p1 - p0; nd = norm(dir);
            if nd < eps, pt = V(1,:); return; end
            dir = dir / nd;
            F = [];
            try, F = double(p.Faces); catch, end
            if isempty(F) || size(F,2) < 3
                pt = closestVertexToRay(V, p0, dir); return;
            end
            F = F(:,1:3);
            nV = size(V,1);
            ok = all(isfinite(F),2) & all(F>=1,2) & all(F<=nV,2);
            F = F(ok,:);
            if isempty(F)
                pt = closestVertexToRay(V, p0, dir); return;
            end
            if size(F,1) > 24000
                F = F(1:2:end,:);
            end
            v0 = V(F(:,1),:); v1 = V(F(:,2),:); v2 = V(F(:,3),:);
            e1 = v1 - v0; e2 = v2 - v0;
            h = cross(repmat(dir, size(e1,1), 1), e2, 2);
            a = sum(e1 .* h, 2);
            valid = abs(a) > 1e-10;
            f = zeros(size(a)); f(valid) = 1 ./ a(valid);
            s = p0 - v0;
            u = f .* sum(s .* h, 2);
            q = cross(s, e1, 2);
            vv = f .* sum(repmat(dir, size(q,1), 1) .* q, 2);
            t = f .* sum(e2 .* q, 2);
            hit = valid & u>=0 & vv>=0 & (u+vv)<=1 & t>1e-4;
            if ~any(hit)
                pt = closestVertexToRay(V, p0, dir); return;
            end
            tt = t; tt(~hit) = inf;
            [~, i] = min(tt);
            pt = p0 + tt(i) * dir;
        catch
        end
    end

    function pt = closestVertexToRay(V, p0, dir)
        W = V - p0;
        t = W * dir(:);
        perp2 = sum((W - t.*dir).^2, 2);
        cand = perp2 < (0.02^2) & t > 0;
        if any(cand)
            tt = t; tt(~cand) = inf;
            [~, i] = min(tt);
        else
            [~, i] = min(perp2);
        end
        pt = V(i,:);
    end

    function jIdx = nearestJointToPoint(pt)
        jIdx = [];
        if isempty(pt) || any(~isfinite(pt)), return; end
        valid = all(isfinite(S.jointPos), 2);
        if ~any(valid), return; end
        d = sqrt(sum((S.jointPos - pt).^2, 2));
        d(~valid) = inf;
        [best, jIdx] = min(d);
        if ~isfinite(best) || best > 0.12
            jIdx = [];
        end
    end

    function jIdx = preferKnee(jNear, jBody, pt)
        % 点在连杆自己的关节附近就用该连杆（小腿 → 膝）。
        % 只有命中点明显更靠近另一个关节时才改选（大腿下缘的膝轴）。
        if isempty(jNear) && isempty(jBody), jIdx = []; return; end
        if isempty(jBody) || isempty(pt), jIdx = jNear; return; end
        if isempty(jNear), jIdx = jBody; return; end
        dB = norm(S.jointPos(jBody,:) - pt);
        dN = norm(S.jointPos(jNear,:) - pt);
        if dN + 0.02 < dB
            jIdx = jNear;
        else
            jIdx = jBody;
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
        beep off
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
        setStatus(sprintf('已选 %s = %.1f° — 滚轮 ±2°（滑动条锁定）· 点空白可横滑视图', ...
            shortNames{S.selectedJoint}, v));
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
            % 先把范围撑开再写入，避免新旧限位交叉时 MATLAB 响一声
            set(sldJoint,'Min', min(lim(1), v), 'Max', max(lim(2), v));
            set(sldJoint,'Value', v);
            set(sldJoint,'Min', lim(1), 'Max', lim(2));
            set(edtJoint,'String',sprintf('%.1f',v));
        catch
            try
                ddJoint.Value=j;
                sldJoint.Min=min(lim(1), v); sldJoint.Max=max(lim(2), v);
                sldJoint.Value=v;
                sldJoint.Min=lim(1); sldJoint.Max=lim(2);
                edtJoint.String=sprintf('%.1f',v);
            catch
            end
        end
        S.updating=false;
        updateDurationField();
    end

    function showRow(row, doTl)
        if nargin<2, doTl=true; end
        commitLiveData();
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
        j=S.selectedJoint;
        lim=jointLimDeg(j);
        valDeg=min(max(valDeg,lim(1)),lim(2));
        data(row,j+1)=valDeg;
        jm = [];
        if symmetryEnabled()
            jm = mirrorJoint(j);
            data = writeMirroredDeg(data, row, j, valDeg);
        end
        edtJoint.String=sprintf('%.1f',valDeg);
        % 拖动过程只改缓存和预览，松手再写表格。uitable 整表刷新是卡顿的主要来源。
        if live && ~finalize
            S.liveData = data;
            nowt = tic;
            if S.lastPreviewTic==0 || toc(S.lastPreviewTic) > 0.016
                S.lastPreviewTic = nowt;
                refreshPreview(deg2rad(data(row,2:end)), '', 'fast');
            end
            return;
        end
        S.liveData = [];
        S.updating=true; tbl.Data=data; S.updating=false; S.seq=[];
        refreshPreview(deg2rad(data(row,2:end)), sprintf('关键帧 #%d',row), 'fast');
        if finalize
            msg = sprintf('KF#%d  %s = %.1f°',row,shortNames{j},valDeg);
            if ~isempty(jm)
                msg = sprintf('%s  |  对称 %s = %.1f°', msg, shortNames{jm}, data(row,jm+1));
            end
            setStatus(msg);
        end
    end

    function tf = symmetryEnabled()
        tf = false;
        try, tf = isgraphics(chkSym) && get(chkSym,'Value')==1; catch, end
    end

    function jm = mirrorJoint(j)
        [jm, ~] = mirrorJointSign(j);
    end

    function [jm, sgn] = mirrorJointSign(j)
        % 模型左右轴：髋 pitch、膝、踝同向；roll 与 yaw 相反。
        jm = []; sgn = 1;
        if isempty(j) || j<1 || j>nJ, return; end
        name = order{j};
        if startsWith(name,'r_')
            other = ['l_' name(3:end)];
        elseif startsWith(name,'l_')
            other = ['r_' name(3:end)];
        else
            return;
        end
        jm = find(strcmp(order, other), 1);
        if isempty(jm), return; end
        if contains(name,'yaw') || contains(name,'hip_roll')
            sgn = -1;
        end
    end

    function data = writeMirroredDeg(data, row, j, valDeg)
        [jm, sgn] = mirrorJointSign(j);
        if isempty(jm), return; end
        mv = sgn * valDeg;
        limM = jointLimDeg(jm);
        data(row, jm+1) = min(max(mv, limM(1)), limM(2));
    end

    function data = mirrorRowFromSource(data, row, srcJoint)
        row = max(1, min(row, size(data,1)));
        prefix = 'r_';
        if srcJoint>=1 && srcJoint<=nJ && startsWith(order{srcJoint}, 'l_')
            prefix = 'l_';
        end
        for j = 1:nJ
            if ~startsWith(order{j}, prefix), continue; end
            data = writeMirroredDeg(data, row, j, data(row, j+1));
        end
    end

    function qDeg = clampedDefaultDeg()
        if S.imported
            qDeg = zeros(1, nJ);
            return;
        end
        qDeg = cyberduck.defaultPoseDeg(order);
        for j = 1:nJ
            lim = jointLimDeg(j);
            qDeg(j) = min(max(qDeg(j), lim(1)), lim(2));
        end
    end

    function onHomePose(~,~)
        data = tableDataDeg();
        row = max(1, min(S.selectedRow, size(data, 1)));
        data(row, 2:end) = clampedDefaultDeg();
        setTableDeg(data);
        S.previewReady = false;
        showRow(row);
        setStatus(sprintf('KF#%d 已回到轮行收缩默认姿态', row));
    end

    function onNewMotion(~,~)
        saved = '';
        try
            saved = saveCurrentWork();
        catch ME
            setStatus(['保存当前动作失败: ' ME.message]);
            errordlg(ME.message, '新建动作');
            return;
        end
        setTableDeg([0, clampedDefaultDeg()]);
        S.seq = [];
        S.fingerprint = '';
        S.selectedRow = 1;
        S.previewReady = false;
        showRow(1);
        if isempty(saved)
            setStatus('已新建动作：默认姿态，序列已清空');
        else
            setStatus(['已保存并清空。新动作从默认姿态开始 → ' saved]);
        end
    end

    function pathOut = saveCurrentWork()
        % 当前已是「单帧默认姿态」且没有生成序列时，不重复存盘
        pathOut = '';
        data = tableDataDeg();
        if isempty(data)
            return;
        end
        q0 = clampedDefaultDeg();
        untouched = isempty(S.seq) && size(data, 1) == 1 && ...
            max(abs(data(1, 2:end) - q0)) < 0.05;
        if untouched
            return;
        end
        if ~isempty(S.seq)
            seq = S.seq;
        else
            n = size(data, 1);
            kf = struct('t', cell(1, n), 'q', cell(1, n));
            for i = 1:n
                kf(i).t = data(i, 1);
                kf(i).q = deg2rad(data(i, 2:end));
            end
            seq = cyberduck.makeSequence(kf, 'Name', 'edited_motion', ...
                'SampleRateHz', editNum(edtFs, 50), 'Method', 'pchip', ...
                'JointOrder', order, 'RobotName', 'CyberDuck_V2');
        end
        name = 'edited_motion';
        if isfield(seq, 'name') && ~isempty(seq.name)
            name = char(seq.name);
        end
        demos = {'home_hold', 'nod_hello', 'lean_forward'};
        seqDir = fullfile(cyberduck.projectRoot(), 'sequences');
        if ~isfolder(seqDir), mkdir(seqDir); end
        dest = fullfile(seqDir, [name '.json']);
        if any(strcmp(name, demos)) || isfile(dest)
            name = ['motion_' datestr(now, 'yyyymmdd_HHMMSS')]; %#ok<DATST>
            dest = fullfile(seqDir, [name '.json']);
        end
        seq.name = name;
        pathOut = cyberduck.saveSequence(seq, dest);
    end

    function paintSymButton()
        try
            if get(chkSym,'Value')==1
                set(chkSym,'BackgroundColor',C.good,'String','对称：开');
            else
                set(chkSym,'BackgroundColor',C.panel2,'String','对称：关');
            end
        catch
        end
    end

    function onSymmetryToggle(~,~)
        paintSymButton();
        if ~symmetryEnabled()
            highlightOnly();
            setStatus('左右腿对称已关闭');
            return;
        end
        data = tableDataDeg();
        row = max(1, min(S.selectedRow, size(data,1)));
        data = mirrorRowFromSource(data, row, S.selectedJoint);
        S.updating = true; tbl.Data = data; S.updating = false; S.seq = [];
        refreshPreview(deg2rad(data(row,2:end)), sprintf('关键帧 #%d', row), 'fast');
        syncJointEditor();
        updateDurationField();
        setStatus('左右腿对称已开启：对侧髋 pitch、膝、踝同号，roll / yaw 取反');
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
        S.selectedRow = event.Indices(1,1);
        if size(event.Indices, 2) >= 2 && event.Indices(1,2) >= 2
            j = event.Indices(1,2) - 1;   % 列2起 = 本机 ID 1–15
            if j >= 1 && j <= nJ
                setTableJointArmed(true);
                selectJointForEdit(j);    % 预览黄箭头 / 滑条同步；滚轮改角不横滑
            else
                setTableJointArmed(false);
                syncJointEditor();
            end
        else
            % 点到 t_s 或清空选择 → 滚轮恢复为序列视图横滑
            setTableJointArmed(false);
            syncJointEditor();
            setStatus('未选关节：在表格空白处滚轮可左右滑动序列视图');
        end
        refreshPreview(rowQRad(S.selectedRow),sprintf('关键帧 #%d',S.selectedRow),'fast');
        data=tableDataDeg(); setPlayT(data(S.selectedRow,1),false);
        updateDurationField(); redrawTimeline();
    end

    function onEdit(~,event)
        if S.updating, return; end
        editedJoint = false;
        if ~isempty(event.Indices)
            S.selectedRow = event.Indices(1,1);
            if event.Indices(1,2) >= 2
                j = event.Indices(1,2) - 1;
                if j >= 1 && j <= nJ
                    S.selectedJoint = j;
                    editedJoint = true;
                end
            end
        end
        if editedJoint && symmetryEnabled() && S.selectedJoint>=1 && S.selectedJoint<=nJ
            data = tableDataDeg();
            row = max(1, min(S.selectedRow, size(data,1)));
            data = writeMirroredDeg(data, row, S.selectedJoint, data(row, S.selectedJoint+1));
            S.updating = true; tbl.Data = data; S.updating = false;
        end
        S.seq=[];
        if editedJoint
            setTableJointArmed(true);
            selectJointForEdit(S.selectedJoint);
        else
            setTableJointArmed(false);
            syncJointEditor();
        end
        refreshPreview(rowQRad(S.selectedRow),sprintf('关键帧 #%d',S.selectedRow),'fast');
        redrawTimeline(); updateTimelineLimits(); updateDurationField();
    end

    function onJointPick(~,~)
        if S.updating, return; end
        S.selectedJoint=ddJoint.Value; syncJointEditor(); highlightOnly();
        extra = '';
        jm = mirrorJoint(S.selectedJoint);
        if symmetryEnabled() && ~isempty(jm)
            extra = sprintf('（对称 %s）', shortNames{jm});
        end
        setStatus(sprintf('已选 %s%s — 拖滑条调节角度', shortNames{S.selectedJoint}, extra));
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

    function data = lockKeyframeTimes(data)
        % 每个关键帧固定 0.5 秒
        S.defaultDt = 0.5;
        edtDt.String = '0.50';
        data(:,1) = (0:size(data,1)-1).' * 0.5;
    end

    function onInvertJoint(~,~)
        j = S.selectedJoint;
        if isempty(j) || j < 1 || j > nJ
            errordlg('请先在表格里点选一个关节列。','反向关节');
            return;
        end
        data = tableDataDeg();
        lim = jointLimDeg(j);
        data(:, j+1) = -data(:, j+1);
        for row = 1:size(data, 1)
            data(row, j+1) = min(max(data(row, j+1), lim(1)), lim(2));
            if symmetryEnabled()
                data = writeMirroredDeg(data, row, j, data(row, j+1));
            end
        end
        seq = [];
        if ~isempty(S.seq) && isfield(S.seq, 'q') && size(S.seq.q, 2) >= j
            seq = S.seq;
            seq.q(:, j) = -seq.q(:, j);
            limR = deg2rad(lim);
            seq.q(:, j) = min(max(seq.q(:, j), limR(1)), limR(2));
            if isfield(seq, 'keyframes_q') && ~isempty(seq.keyframes_q) && size(seq.keyframes_q, 2) >= j
                seq.keyframes_q(:, j) = -seq.keyframes_q(:, j);
                seq.keyframes_q(:, j) = min(max(seq.keyframes_q(:, j), limR(1)), limR(2));
            end
            if symmetryEnabled()
                [jm, sgn] = mirrorJointSign(j);
                if ~isempty(jm)
                    seq.q(:, jm) = sgn * seq.q(:, j);
                    if isfield(seq, 'keyframes_q') && ~isempty(seq.keyframes_q)
                        seq.keyframes_q(:, jm) = sgn * seq.keyframes_q(:, j);
                    end
                end
            end
        end
        setTableDeg(data);
        if ~isempty(seq)
            S.seq = seq;
            redrawWave();
        end
        showRow(S.selectedRow);
        setStatus(sprintf('已反向 %s：全部关键帧取反', shortNames{j}));
    end

    function onDurationEdit(~,~)
        data = lockKeyframeTimes(tableDataDeg());
        setTableDeg(data); showRow(S.selectedRow);
        edtDur.String = '0.50';
        setStatus('每个关键帧固定 0.50 秒');
    end

    function onAddKf(~,~)
        data=tableDataDeg();
        last=data(end,:);
        data = lockKeyframeTimes([data; last]);
        setTableDeg(data); showRow(size(data,1));
    end

    function onInsertKf(~,~)
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        newRow=data(row,:);
        data=[data(1:row,:); newRow; data(row+1:end,:)];
        data=lockKeyframeTimes(data);
        setTableDeg(data); showRow(row+1);
    end

    function onCopyKf(~,~)
        data=tableDataDeg(); row=max(1,min(S.selectedRow,size(data,1)));
        newRow=data(row,:);
        data=[data(1:row,:); newRow; data(row+1:end,:)];
        data=lockKeyframeTimes(data);
        setTableDeg(data); showRow(row+1);
        setStatus(sprintf('已复制 KF#%d → KF#%d（+0.50s）',row,row+1));
    end

    function onDelKf(~,~)
        data=tableDataDeg();
        if size(data,1)<=1, errordlg('至少保留 1 个关键帧','提示'); return; end
        row=max(1,min(S.selectedRow,size(data,1)));
        data(row,:)=[]; setTableDeg(data); showRow(min(row,size(data,1)));
    end

    function onRespace(~,~)
        data=lockKeyframeTimes(tableDataDeg());
        setTableDeg(data); showRow(S.selectedRow);
        setStatus('已按每帧 0.50s 排开');
    end

    function onPlay(~,~)
        if S.playing, return; end
        if isempty(S.seq), onBuild(); if isempty(S.seq), return; end; end
        S.playing=true; set(btnPlay,'Enable','off'); setStatus('播放中…');
        t=S.seq.t(:); q=S.seq.q;
        dt=[diff(t); max(median(diff(t)),1/S.seq.sample_rate_hz)];
        rate=max(sldSpeed.Value,0.05);
        k0=find(t>=sldTimeValue()-1e-9,1,'first'); if isempty(k0), k0=1; end
        drawn = tic;
        for k=k0:numel(t)
            if ~S.playing||~isvalid(fig), break; end
            % 采样可能是 50Hz，画面按约 30fps 更新，避免每个采样点都 show
            if k==numel(t) || toc(drawn) >= 1/30
                if ~fastPose(q(k,:))
                    refreshPreview(q(k,:), sprintf('t=%.2fs',t(k)), 'full');
                end
                drawn = tic;
            end
            setPlayT(t(k), false);
            if isgraphics(S.tlPlayhead), set(S.tlPlayhead,'XData',[t(k) t(k)]); end
            pause(dt(k)/rate);
        end
        S.playing=false;
        if isvalid(fig), set(btnPlay,'Enable','on'); setStatus('播放结束'); end
    end

    function onStop(~,~)
        S.playing=false; set(btnPlay,'Enable','on'); setStatus('已停止');
    end

    function onBuild(~,~)
        data=lockKeyframeTimes(tableDataDeg());
        setTableDeg(data);
        n=size(data,1);
        if n<2, errordlg('至少 2 个关键帧','提示'); return; end
        kf=struct('t',cell(1,n),'q',cell(1,n));
        for i=1:n, kf(i).t=data(i,1); kf(i).q=deg2rad(data(i,2:end)); end
        presets=get(ddPreset,'String'); name='edited_motion';
        if ddPreset.Value>1, name=presets{ddPreset.Value}; end
        if S.imported, name='edited_motion'; end   % 导入机器人的动作不占用示例文件名
        name=guardPresetOverwrite(name);   % 别让一次"生成序列"就把内置示例覆盖掉
        try
            if S.imported
                S.seq=cyberduck.makeSequence(kf,'Name',name, ...
                    'FramesPerSpan',25,'Method','linear', ...
                    'JointOrder',order,'Limits',limitsRad,'RobotName',S.robotName);
            else
                S.seq=cyberduck.makeSequence(kf,'Name',name, ...
                    'FramesPerSpan',25,'Method','linear', ...
                    'JointOrder',order,'RobotName','CyberDuck_V2');
            end
            out=cyberduck.saveSequence(S.seq);
            S.fingerprint=cyberduck.sequenceFingerprint(S.seq);
            redrawWave();
            edtFs.String = sprintf('%.0f', S.seq.sample_rate_hz);
            updateTimelineLimits();
            setStatus(sprintf('已保存 %s：%d 个关键帧 × 0.5s，每段均匀 25 帧，共 %d 帧', ...
                out, n, numel(S.seq.t)));
        catch ME
            setStatus(['生成失败: ' ME.message]); errordlg(ME.message,'校验失败');
        end
    end

    function onConfirm(~,~)
        if isempty(S.seq), onBuild(); end
        if isempty(S.seq), return; end
        try
            setStatus('孪生回放中…'); drawnow;
            if S.imported
                cyberduck.confirmInTwin(S.seq,'Backend','rbt', ...
                    'PlaybackSpeed',sldSpeed.Value,'Robot',S.robot);
            else
                cyberduck.confirmInTwin(S.seq,'Backend','rbt','PlaybackSpeed',sldSpeed.Value);
            end
            setStatus('孪生确认完成');
        catch ME
            setStatus(['确认失败: ' ME.message]); errordlg(ME.message,'确认失败');
        end
    end

    function name = guardPresetOverwrite(name)
        % 生成序列按下拉框的名字存盘：加载了示例再改，就会把示例本身覆盖掉。
        % 首次覆盖同一示例时问一次，本次会话内记住选择。
        demos = {'home_hold','nod_hello','lean_forward'};
        if ~any(strcmp(name, demos)) || any(strcmp(name, S.overwriteOk))
            return;
        end
        path = fullfile(cyberduck.projectRoot(),'sequences',[name '.json']);
        if ~isfile(path)
            return;
        end
        choice = '另存为 edited_motion';
        try
            choice = uiconfirm(fig, ...
                sprintf('sequences/%s.json 已存在，要覆盖这个内置示例吗？', name), ...
                '覆盖示例', 'Options', {'另存为 edited_motion','覆盖'}, ...
                'DefaultOption', 1, 'CancelOption', 1);
        catch
        end
        if strcmp(choice, '覆盖')
            S.overwriteOk{end+1} = name;
        else
            name = 'edited_motion';
        end
    end

    function onExecute(~,~)
        if isempty(S.seq), errordlg('请先生成序列','提示'); return; end
        dry = get(chkDry,'Value')==1;
        port = strtrim(get(edtPort,'String'));
        if ~dry && isempty(port)
            errordlg('取消「仅导出 (DryRun)」时必须先填串口名（例如 COM3）','缺少串口');
            return;
        end

        defaultDir = fullfile(cyberduck.projectRoot(), 'deploy', 'out');
        if ~isfolder(defaultDir), mkdir(defaultDir); end
        base0 = S.seq.name;
        if isempty(base0), base0 = 'edited_motion'; end

        idHint = machineIdHintText();
        remind = sprintf([ ...
            '将导出一份关节 CSV（列序 = 本机 ID 1–15，不写 JSON）：\n\n', ...
            '  • <名称>_joints.csv    实机 / SDK 回放\n\n', ...
            '关节列顺序：\n%s\n', ...
            '命名规则：只填「名称」前缀，程序自动加 _joints.csv。\n', ...
            '示例：名称 = %s  →  %s_joints.csv\n\n', ...
            '默认目录：\n  %s\n\n', ...
            '点「打开资源管理器」后选择目录并确认文件名。'], ...
            idHint, base0, base0, defaultDir);
        choice = questdlg(remind, '导出部署包 — 目录与命名', ...
            '打开资源管理器…', '取消', '打开资源管理器…');
        if ~strcmp(choice, '打开资源管理器…')
            setStatus('已取消导出');
            return;
        end

        [f, pth] = uiputfile( ...
            {'*_joints.csv','关节 CSV (*_joints.csv)'; ...
             '*.csv','CSV 文件 (*.csv)'; ...
             '*.*','所有文件'}, ...
            '选择导出目录与文件名（只写 _joints.csv）', ...
            fullfile(defaultDir, [base0 '_joints.csv']));
        if isequal(f, 0) || isequal(pth, 0)
            setStatus('已取消导出');
            return;
        end

        [~, stem, ~] = fileparts(f);
        baseName = regexprep(stem, '(_joints|_deploy)$', '', 'ignorecase');
        if isempty(baseName)
            errordlg('文件名不能为空。请使用类似 motion_joints.csv 的名称。','导出');
            return;
        end

        setStatus(sprintf('导出中… → %s', pth)); drawnow;
        try
            result = cyberduck.executeOnRobot(S.seq, 'DryRun', dry, 'Port', port, ...
                'RequireFingerprint', S.fingerprint, ...
                'OutDir', pth, 'BaseName', baseName);
            if result.dry_run
                setStatus(sprintf('已导出 %d 帧 → %s%s', ...
                    result.frames, pth, [baseName '_joints.csv']));
                msgbox(sprintf([ ...
                    '导出完成（仅文件，未下发串口）\n\n', ...
                    '目录：\n  %s\n\n', ...
                    '文件：\n  %s\n\n', ...
                    '列序：本机 ID 1–15\n', ...
                    'fingerprint: %s'], ...
                    pth, [baseName '_joints.csv'], ...
                    result.fingerprint), '导出完成', 'help');
            else
                pname = port;
                if isfield(result,'port'), pname = result.port; end
                setStatus(sprintf('已向 %s 下发 %d 帧；文件在 %s', ...
                    pname, result.frames, pth));
            end
        catch ME
            setStatus(['导出失败: ' ME.message]); errordlg(ME.message,'导出失败');
        end
    end

    function txt = machineIdHintText()
        catM = cyberduck.loadCatalog();
        n = numel(catM.machine_joint_order);
        lines = cell(1, n);
        for ii = 1:n
            lab = catM.machine_joint_labels{ii};
            lines{ii} = sprintf('  %2d  %s', ii, lab);
        end
        txt = strjoin(lines, sprintf('\n'));
    end

    function onImportPose(~,~)
        % 导入当前姿态：按本机 ID 1–15 顺序粘贴角度，映射到内部 actuated 顺序后预览。
        if S.imported
            errordlg('导入姿态的本机 ID 约定仅适用于内置 CyberDuck；请先点「内置」。','提示');
            return;
        end
        hint = sprintf(['粘贴本机 ID 1–15 角度（可只给 1–14，嘴保持原值）。\n', ...
            '分隔：空格 / 逗号 / 分号 / 换行\n\n本机 ID：\n%s'], ...
            machineIdHintText());

        dFig = figure('Name','导入当前姿态（本机 ID）', ...
            'NumberTitle','off','MenuBar','none','ToolBar','none', ...
            'Color',C.panel,'Position',[520 280 540 460], ...
            'WindowStyle','modal','Resize','off');
        uicontrol(dFig,'Style','text','String',hint, ...
            'Units','normalized','Position',[0.04 0.52 0.92 0.44], ...
            'BackgroundColor',C.panel,'ForegroundColor',C.muted, ...
            'FontSize',9,'HorizontalAlignment','left');
        edtPose = uicontrol(dFig,'Style','edit','Max',5,'Min',0, ...
            'String','', ...
            'Units','normalized','Position',[0.04 0.20 0.92 0.30], ...
            'BackgroundColor',C.panel2,'ForegroundColor',C.text, ...
            'FontName','Consolas','FontSize',10,'HorizontalAlignment','left');
        chkDeg = uicontrol(dFig,'Style','checkbox','String','输入为度 (°)，未勾选则按弧度 (rad)', ...
            'Value',0,'Units','normalized','Position',[0.04 0.12 0.70 0.06], ...
            'BackgroundColor',C.panel,'ForegroundColor',C.text,'FontSize',9);
        mkBtn(dFig,'从文件…',[0.04 0.03 0.18 0.07],C.panel2,@onPickPoseFile);
        mkBtn(dFig,'应用并查看',[0.40 0.03 0.26 0.07],C.good,@onApplyPoseDlg);
        mkBtn(dFig,'取消',[0.70 0.03 0.22 0.07],C.danger,@(~,~) close(dFig));

        function onPickPoseFile(~,~)
            [f, p] = uigetfile( ...
                {'*.csv;*.json;*.txt','动作或姿态文件';'*.*','所有文件'}, ...
                '选择关节角度文件');
            if isequal(f, 0), return; end
            path = fullfile(p, f);
            if endsWith(lower(f), '.csv') || endsWith(lower(f), '.json')
                try
                    seq = cyberduck.loadMotionFile(path);
                    applySequenceToEditor(seq);
                    setStatus(sprintf('已导入 %s：%d 帧，可直接 ▶ 播放', ...
                        seq.name, numel(seq.t)));
                    close(dFig);
                catch ME
                    errordlg(ME.message, '导入动作失败');
                end
                return;
            end
            edtPose.String = strtrim(fileread(path));
        end

        function onApplyPoseDlg(~,~)
            raw = edtPose.String;
            if iscell(raw), raw = strjoin(raw, sprintf('\n')); end
            vals = parseAngleList(raw);
            if isempty(vals)
                errordlg('没有解析到数字。请按本机 ID 1–15 粘贴角度。','导入姿态');
                return;
            end
            asDeg = get(chkDeg,'Value') == 1;
            try
                if numel(vals) > 15
                    seq = cyberduck.sequenceFromSamples(vals, asDeg);
                    applySequenceToEditor(seq);
                    setStatus(sprintf('已导入 %d 帧动作，可直接 ▶ 播放', numel(seq.t)));
                else
                    applyImportedPose(vals(:)', asDeg);
                end
                close(dFig);
            catch ME
                errordlg(ME.message, '导入失败');
            end
        end
    end

    function applyImportedPose(vals, asDeg)
        % 表格列已是本机 ID 1–15，直接写入对应列
        vals = double(vals(:)');
        nIn = numel(vals);
        if nIn < 14 || nIn > 15
            error('需要 14 或 15 个角度（本机 ID 1–14 / 1–15），当前 %d 个。', nIn);
        end

        data = tableDataDeg();
        row = max(1, min(S.selectedRow, size(data, 1)));
        qRowDeg = data(row, 2:end);
        if asDeg
            qInDeg = vals;
        else
            qInDeg = rad2deg(vals);
        end
        nApply = min(nIn, nJ);
        for j = 1:nApply
            lim = jointLimDeg(j);
            qRowDeg(j) = min(max(qInDeg(j), lim(1)), lim(2));
        end
        data(row, 2:end) = qRowDeg;
        setTableDeg(data);
        S.previewReady = false;
        showRow(row);
        unitTag = 'rad';
        if asDeg, unitTag = 'deg'; end
        setStatus(sprintf('已导入姿态并查看：KF#%d  本机ID 1–%d（%s）', ...
            row, nApply, unitTag));
    end

    function vals = parseAngleList(raw)
        vals = [];
        if isempty(raw), return; end
        raw = char(string(raw));
        raw = strrep(raw, '，', ',');
        raw = strrep(raw, '；', ';');
        raw = strrep(raw, '、', ',');
        tok = regexp(raw, '[^0-9eE+\-\.]+', 'split');
        tok = tok(~cellfun(@isempty, tok));
        if isempty(tok), return; end
        vals = str2double(tok);
        vals = vals(~isnan(vals));
    end

    function onImportSequence(~,~)
        if S.imported
            errordlg('导入动作按本机 ID 1–15。请先点「内置」回到 CyberDuck。','提示');
            return;
        end
        startDir = fullfile(cyberduck.projectRoot(), 'deploy', 'out');
        if ~isfolder(startDir)
            startDir = cyberduck.projectRoot();
        end
        [f, p] = uigetfile( ...
            {'*_joints.csv;*.csv','关节 CSV (*_joints.csv)'; ...
             '*_deploy.json;*.json','序列 JSON (*.json)'; ...
             '*.*','所有文件'}, ...
            '导入已导出的动作（可播放、可编辑关键帧）', startDir);
        if isequal(f, 0)
            return;
        end
        setStatus(['正在导入 ' f ' …']); drawnow;
        try
            seq = cyberduck.loadMotionFile(fullfile(p, f));
            applySequenceToEditor(seq);
            nKf = numel(seq.keyframes_t);
            setStatus(sprintf('已导入 %s：%d 个关键帧 / %d 帧采样，可直接 ▶ 播放；改表后需重新生成', ...
                seq.name, nKf, numel(seq.t)));
        catch ME
            setStatus(['导入失败: ' ME.message]);
            errordlg(ME.message, '导入动作失败');
        end
    end

    function applySequenceToEditor(seq)
        ord = cellstr(string(seq.joint_order(:)'));
        if ~isequal(ord, order)
            seq = cyberduck.toMachineSequence(seq);
        end
        if isfield(seq, 'keyframes_t') && ~isempty(seq.keyframes_t)
            setTableDeg([seq.keyframes_t(:), rad2deg(seq.keyframes_q)]);
        else
            idx = unique(round(linspace(1, numel(seq.t), min(8, numel(seq.t)))));
            setTableDeg([seq.t(idx), rad2deg(seq.q(idx, :))]);
        end
        % setTableDeg 会清掉序列；导入后把完整采样挂回去，播放不用重生成
        S.seq = seq;
        S.fingerprint = cyberduck.sequenceFingerprint(seq);
        redrawWave();
        if isfield(seq, 'sample_rate_hz') && ~isempty(seq.sample_rate_hz)
            edtFs.String = sprintf('%g', seq.sample_rate_hz);
        end
        data = tableDataDeg();
        if size(data, 1) >= 2
            S.defaultDt = median(diff(data(:, 1)));
            edtDt.String = sprintf('%.2f', S.defaultDt);
        end
        S.previewReady = false;
        showRow(1);
        redrawTimeline();
        updateTimelineLimits();
    end

    function onLoadPreset(~,~)
        if S.imported
            errordlg('示例动作属于内置 CyberDuck；请先点「内置」回到 CyberDuck，再加载示例。','提示');
            return;
        end
        presets=get(ddPreset,'String'); v=presets{ddPreset.Value};
        if contains(v,'当前'), return; end
        path=fullfile(cyberduck.projectRoot(),'sequences',[v '.json']);
        if ~isfile(path), cyberduck.createDemoMotions(); end
        seq=cyberduck.loadSequence(path);
        % 旧示例可能是 actuated 顺序：统一重排到本机 ID 再填表
        if ~isequal(cellstr(string(seq.joint_order(:)')), order)
            seq = cyberduck.toMachineSequence(seq);
        end
        if isfield(seq,'keyframes_t')
            setTableDeg([seq.keyframes_t(:), rad2deg(seq.keyframes_q)]);
        else
            idx=unique(round(linspace(1,numel(seq.t),min(8,numel(seq.t)))));
            setTableDeg([seq.t(idx), rad2deg(seq.q(idx,:))]);
        end
        S.seq=seq; S.fingerprint=cyberduck.sequenceFingerprint(seq);
        redrawWave();
        if isfield(seq,'sample_rate_hz'), edtFs.String=sprintf('%g',seq.sample_rate_hz); end
        data=tableDataDeg();
        if size(data,1)>=2
            S.defaultDt=median(diff(data(:,1))); edtDt.String=sprintf('%.2f',S.defaultDt);
        end
        S.previewReady=false; % 强制重画可见预览
        showRow(1); setStatus(['已加载 ' v]);
    end

    function onClose(~,~)
        S.playing=false;
        try, stop(commitTimer); delete(commitTimer); catch, end
        delete(fig);
    end

try, cyberduck.createDemoMotions(); catch, end
end

function data = waveCheckRows(names)
names = names(:);
n = numel(names);
data = cell(n, 2);
for i = 1:n
    data{i,1} = true;
    data{i,2} = names{i};
end
end

function names = shortenJointNames(order)
names=cell(size(order));
for i=1:numel(order), names{i}=regexprep(order{i},'_joint$',''); end
end

function [jTable, jScroll] = findJavaJTable(hFig)
%FINDJAVAJTABLE 找 uitable 的 JTable 及其外层 JScrollPane。
jTable = []; jScroll = [];
try
    warning('off', 'MATLAB:HandleGraphics:ObsoletedProperty:JavaFrame');
    jf = get(hFig, 'JavaFrame');
    if isempty(jf), return; end
    root = jf.getFigurePanelContainer;
    [jTable, jScroll] = findJTableRecursive(root);
catch
    jTable = []; jScroll = [];
end
end

function [jTable, jScroll] = findJTableRecursive(parent)
jTable = []; jScroll = [];
if isempty(parent), return; end
try
    if isa(parent, 'javax.swing.JScrollPane')
        view = parent.getViewport.getView;
        if isa(view, 'javax.swing.JTable')
            jTable = view;
            jScroll = parent;
            return;
        end
    end
    if isa(parent, 'javax.swing.JTable')
        jTable = parent;
        try
            p = parent.getParent;
            while ~isempty(p)
                if isa(p, 'javax.swing.JScrollPane')
                    jScroll = p; break;
                end
                p = p.getParent;
            end
        catch
        end
        return;
    end
    comps = parent.getComponents;
    for i = 1:numel(comps)
        [jTable, jScroll] = findJTableRecursive(comps(i));
        if ~isempty(jTable), return; end
    end
catch
    jTable = []; jScroll = [];
end
end

function names = idJointNames(order, labels)
% 表头：1:右踝/右轮 或 1:r_ankle
names = cell(size(order));
for i = 1:numel(order)
    if nargin >= 2 && ~isempty(labels) && numel(labels) >= i && ~isempty(labels{i})
        names{i} = sprintf('%d:%s', i, labels{i});
    else
        names{i} = sprintf('%d:%s', i, regexprep(order{i}, '_joint$', ''));
    end
end
end

function [robot, order, linkNames, limits, robotName] = loadUrdfRobot(urdfPath)
%LOADURDFROBOT 从 URDF 建 rigidBodyTree，并抽出可驱动的转动关节。
% 只保留 revolute / continuous：本编辑器的角度控件按"度"工作，
% 移动关节（prismatic）单位不同，会被跳过（数量在返回值里体现）。

root = fileparts(urdfPath);
meshCands = {root, fullfile(root, 'meshes'), fullfile(root, '..', 'meshes')};
robot = [];
for k = 1:numel(meshCands)
    try
        robot = importrobot(urdfPath, 'MeshPath', meshCands{k});
        break;
    catch
        robot = [];
    end
end
if isempty(robot)
    robot = importrobot(urdfPath);
end
robot.DataFormat = 'struct';
try, robot.Gravity = [0 0 -9.81]; catch, end

order = {}; linkNames = {}; limits = struct();
for i = 1:numel(robot.Bodies)
    b = robot.Bodies{i};
    jn = '';
    try, jn = char(b.Joint.Name); catch, end
    if isempty(jn), continue; end

    jt = 'revolute';
    try, jt = lower(char(b.Joint.Type)); catch, end
    if ~any(strcmp(jt, {'revolute','continuous'})), continue; end

    lim = [-pi pi];
    try
        L = double(b.Joint.PositionLimits(:).');
        if numel(L) == 2 && all(isfinite(L)) && L(2) > L(1)
            lim = L;
        end
    catch
    end

    order{end+1} = jn;                 %#ok<AGROW>
    linkNames{end+1} = char(b.Name);   %#ok<AGROW>
    limits.(jn) = lim;
end

[~, robotName] = fileparts(urdfPath);
if isempty(robotName), robotName = 'imported_robot'; end
end
