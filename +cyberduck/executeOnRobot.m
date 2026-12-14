function result = executeOnRobot(seqOrPath, varargin)
%EXECUTEONROBOT 把孪生确认过的关节位置导出/下发到 CyberDuck 实机。
%
% 内部序列仍为 actuated 顺序；写出与串口帧按本机 machine_joint_order（ID 1–15）重排。
%
% Name-Value:
%   Port ('')           串口名，如 'COM3'；空则只导出部署包
%   BaudRate (921600)
%   DryRun (true)       true: 只写部署文件，不打开串口
%   RequireFingerprint ('')  若非空，必须与序列指纹一致才下发
%   OutDir ('')         导出目录；空则 deploy/out
%   BaseName ('')       文件名前缀；空则用 seq.name
%                       实际写出：<BaseName>_joints.csv / <BaseName>_deploy.json

p = inputParser;
addParameter(p, 'Port', '', @ischar);
addParameter(p, 'BaudRate', 921600, @isnumeric);
addParameter(p, 'DryRun', true, @islogical);
addParameter(p, 'RequireFingerprint', '', @ischar);
addParameter(p, 'OutDir', '', @(x) ischar(x) || isstring(x));
addParameter(p, 'BaseName', '', @(x) ischar(x) || isstring(x));
parse(p, varargin{:});

if ischar(seqOrPath) || isstring(seqOrPath)
    seqPath = char(seqOrPath);
    seq = cyberduck.loadSequence(seqPath);
else
    seq = seqOrPath;
    seqPath = '';
    report = cyberduck.validateSequence(seq);
    assert(report.ok, strjoin(report.errors, '; '));
end

fp = cyberduck.sequenceFingerprint(seq);
if ~isempty(p.Results.RequireFingerprint)
    assert(strcmp(fp, p.Results.RequireFingerprint), ...
        '指纹不匹配：孪生确认与实机执行必须是同一套关节位置（%s vs %s）', ...
        p.Results.RequireFingerprint, fp);
end

root = cyberduck.projectRoot();
deployDir = char(p.Results.OutDir);
if isempty(deployDir)
    deployDir = fullfile(root, 'deploy', 'out');
end
if ~isfolder(deployDir)
    mkdir(deployDir);
end

baseName = char(p.Results.BaseName);
if isempty(baseName)
    baseName = seq.name;
end
baseName = regexprep(baseName, '(_joints|_deploy)?\.(csv|json)$', '', 'ignorecase');
baseName = regexprep(baseName, '[\\/:*?"<>|]+', '_');
assert(~isempty(baseName), '导出文件名不能为空');

% 导出/下发：按本机 ID 1–15 重排列（与编辑器内部顺序可能不同）
seqDeploy = cyberduck.toMachineSequence(seq);
seqDeploy.source_fingerprint = fp;

jsonOut = fullfile(deployDir, [baseName '_deploy.json']);
cyberduck.saveSequence(seqDeploy, jsonOut);

csvOut = fullfile(deployDir, [baseName '_joints.csv']);
cyberduck.writeJointCsv(seqDeploy, csvOut);

result = struct();
result.fingerprint = fp;
result.json = jsonOut;
result.csv = csvOut;
result.out_dir = deployDir;
result.base_name = baseName;
result.joint_order_scheme = 'machine_id';
result.joint_order = seqDeploy.joint_order;
result.dry_run = p.Results.DryRun;
result.frames = numel(seq.t);
result.joints = numel(seqDeploy.joint_order);

fprintf('[cyberduck] 实机部署包已生成（列序 = 本机 ID 1–15）\n');
fprintf('  fingerprint : %s\n', fp);
fprintf('  out_dir     : %s\n', deployDir);
fprintf('  base_name   : %s\n', baseName);
fprintf('  json        : %s\n', jsonOut);
fprintf('  csv         : %s\n', csvOut);
for i = 1:numel(seqDeploy.joint_order)
    fprintf('  ID %2d      : %s\n', i, seqDeploy.joint_order{i});
end

if p.Results.DryRun || isempty(p.Results.Port)
    fprintf('[cyberduck] DryRun/无串口：未向实机发送。连接后设置 DryRun=false, Port=''COMx''。\n');
    return;
end

% 串口下发：帧格式 = [t_ms:uint32][q:float32 x 15]，小端；q 为本机 ID 顺序
s = serialport(p.Results.Port, p.Results.BaudRate);
cleaner = onCleanup(@() delete(s));
writeline(s, sprintf('CYBERDUCK_SEQ %s %d %d', fp, numel(seqDeploy.t), numel(seqDeploy.joint_order)));
pause(0.05);
for k = 1:numel(seqDeploy.t)
    t_ms = uint32(round(seqDeploy.t(k) * 1000));
    frame = [typecast(t_ms, 'uint8'), typecast(single(seqDeploy.q(k, :)), 'uint8')];
    write(s, frame, 'uint8');
end
writeline(s, 'CYBERDUCK_SEQ_END');
fprintf('[cyberduck] 已向 %s 下发 %d 帧关节位置（本机 ID 顺序）。\n', ...
    p.Results.Port, numel(seqDeploy.t));
result.dry_run = false;
result.port = p.Results.Port;
end
