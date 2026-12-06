function result = executeOnRobot(seqOrPath, varargin)
%EXECUTEONROBOT 把孪生确认过的同一套关节位置下发到 CyberDuck 实机。
%
% 不做重映射、不做单位换算、不改顺序——与 confirmInTwin 读同一文件。
%
% Name-Value:
%   Port ('')           串口名，如 'COM3'；空则只导出部署包
%   BaudRate (921600)
%   DryRun (true)       true: 只写部署文件，不打开串口
%   RequireFingerprint ('')  若非空，必须与序列指纹一致才下发

p = inputParser;
addParameter(p, 'Port', '', @ischar);
addParameter(p, 'BaudRate', 921600, @isnumeric);
addParameter(p, 'DryRun', true, @islogical);
addParameter(p, 'RequireFingerprint', '', @ischar);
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
deployDir = fullfile(root, 'deploy', 'out');
if ~isfolder(deployDir)
    mkdir(deployDir);
end

% 部署包：JSON（人读）+ CSV（固件/SDK 易解析）+ BIN 头信息
jsonOut = fullfile(deployDir, [seq.name '_deploy.json']);
cyberduck.saveSequence(seq, jsonOut);

csvOut = fullfile(deployDir, [seq.name '_joints.csv']);
cyberduck.writeJointCsv(seq, csvOut);

result = struct();
result.fingerprint = fp;
result.json = jsonOut;
result.csv = csvOut;
result.dry_run = p.Results.DryRun;
result.frames = numel(seq.t);
result.joints = numel(seq.joint_order);

fprintf('[cyberduck] 实机部署包已生成（与孪生同一套 q）\n');
fprintf('  fingerprint : %s\n', fp);
fprintf('  json        : %s\n', jsonOut);
fprintf('  csv         : %s\n', csvOut);

if p.Results.DryRun || isempty(p.Results.Port)
    fprintf('[cyberduck] DryRun/无串口：未向实机发送。连接后设置 DryRun=false, Port=''COMx''。\n');
    return;
end

% 串口下发：帧格式 = [t_ms:uint32][q:float32 x 15]，小端
s = serialport(p.Results.Port, p.Results.BaudRate);
cleaner = onCleanup(@() delete(s));
% 握手
writeline(s, sprintf('CYBERDUCK_SEQ %s %d %d', fp, numel(seq.t), numel(seq.joint_order)));
pause(0.05);
for k = 1:numel(seq.t)
    t_ms = uint32(round(seq.t(k) * 1000));
    frame = [typecast(t_ms, 'uint8'), typecast(single(seq.q(k, :)), 'uint8')];
    write(s, frame, 'uint8');
end
writeline(s, 'CYBERDUCK_SEQ_END');
fprintf('[cyberduck] 已向 %s 下发 %d 帧关节位置。\n', p.Results.Port, numel(seq.t));
result.dry_run = false;
result.port = p.Results.Port;
end
