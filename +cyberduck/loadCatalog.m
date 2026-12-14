function cat = loadCatalog()
%LOADCATALOG 加载与实机一致的关节目录（名称、限位、HOME/STAND）。
root = cyberduck.projectRoot();
jsonPath = fullfile(root, 'robot', 'joint_catalog.json');
txt = fileread(jsonPath);
cat = jsondecode(txt);
% jsondecode 把数组变成 column cell/string；统一成 row cellstr
cat.joint_order_all = cellstr(string(cat.joint_order_all(:)'));
cat.actuated_joint_order = cellstr(string(cat.actuated_joint_order(:)'));
cat.position_joint_order = cellstr(string(cat.position_joint_order(:)'));
cat.velocity_joint_order = cellstr(string(cat.velocity_joint_order(:)'));
if isfield(cat, 'machine_joint_order')
    cat.machine_joint_order = cellstr(string(cat.machine_joint_order(:)'));
else
    cat.machine_joint_order = cat.actuated_joint_order;
end
if isfield(cat, 'machine_joint_labels')
    cat.machine_joint_labels = cellstr(string(cat.machine_joint_labels(:)'));
else
    cat.machine_joint_labels = cat.machine_joint_order;
end
end
