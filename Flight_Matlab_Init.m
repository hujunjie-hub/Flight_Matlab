function root = Flight_Matlab_Init(profile)
%FLIGHT_MATLAB_INIT Initialize the default profile or override module folders.
arguments
    profile (1,1) struct = struct
end
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'script'));
[~,~,selection] = flight_startup(true,profile);
build = fullfile(root,'work','simulink',strjoin(string(struct2cell(selection)),'_'));
Simulink.fileGenControl('set','CacheFolder',fullfile(build,'cache'), ...
    'CodeGenFolder',fullfile(build,'codegen'),'createDir',true);
fms_model_init;
controller_model_init;
plant_model_init;
ins_model_init;
end
