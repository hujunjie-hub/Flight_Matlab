function config=ins_model_init
%INS_MODEL_INIT Load the KF-GINS filter and synthetic sensor configuration.
config=load(fullfile(fileparts(mfilename('fullpath')),'kfgins_config.mat'));
flight_reload_model_workspaces('kfgins_config.mat',{'Flight_KfGins','MILSIM'});
end
