function root = projectRoot()
%PROJECTROOT 返回 CyberDuck_MATLAB 工程根目录。
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
end
