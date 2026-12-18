%% 启动 cyberTwin 动作编辑器
try
    root = fileparts(mfilename('fullpath'));
    cd(root);
    setup_path;
    fprintf('[run_editor] launching CyberDuckMotionEditor...\n');
    CyberDuckMotionEditor;
    fprintf('[run_editor] editor opened.\n');
catch ME
    disp(getReport(ME, 'extended'));
    rethrow(ME);
end
