function createDemoMotions()
%CREATEDEMOMOTIONS 生成示例姿势序列（编辑/确认/执行共用）。

cat = cyberduck.loadCatalog();
order = cat.machine_joint_order;   % 本机 ID 1–15，与编辑器表格一致
home = cyberduck.qFromMap(cat.home_joint_pos, order);
stand = cyberduck.qFromMap(cat.stand_joint_pos, order);

% --- 1) HOME 站立保持 ---
kf = struct('t', {0, 1.0}, 'q', {home, home});
seq = cyberduck.makeSequence(kf, 'Name', 'home_hold', 'SampleRateHz', 50);
cyberduck.saveSequence(seq);

% --- 2) 点头打招呼（头颈 pitch 变化，腿保持 stand） ---
nod1 = stand;
nod2 = stand; nod2(strcmp(order, 'neck_pitch_joint')) = -0.55;
nod2(strcmp(order, 'head_pitch_joint')) = 0.55;
nod3 = stand; nod3(strcmp(order, 'neck_pitch_joint')) = -0.25;
nod3(strcmp(order, 'head_pitch_joint')) = 0.25;
nod3(strcmp(order, 'mouth_joint')) = 0.12;
kf = struct('t', {0, 0.6, 1.1, 1.6, 2.2}, ...
    'q', {stand, nod2, nod1, nod3, stand});
seq = cyberduck.makeSequence(kf, 'Name', 'nod_hello', 'SampleRateHz', 50);
cyberduck.saveSequence(seq);

% --- 3) 轻微前倾（姿势编排场景） ---
lean = stand;
lean(strcmp(order, 'r_hip_pitch_joint')) = 0.62;
lean(strcmp(order, 'l_hip_pitch_joint')) = 0.62;
lean(strcmp(order, 'r_calf_joint')) = -0.55;
lean(strcmp(order, 'l_calf_joint')) = -0.55;
lean(strcmp(order, 'neck_pitch_joint')) = -0.20;
kf = struct('t', {0, 0.8, 1.6, 2.4}, 'q', {stand, lean, lean, stand});
seq = cyberduck.makeSequence(kf, 'Name', 'lean_forward', 'SampleRateHz', 50);
cyberduck.saveSequence(seq);

fprintf('[cyberduck] 示例动作已写入 sequences/\n');
end
