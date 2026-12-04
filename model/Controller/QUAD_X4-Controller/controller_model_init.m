function config = controller_model_init
%CONTROLLER_MODEL_INIT Load the QUAD_X4 fast-loop and NMPC settings.
config = load(fullfile(fileparts(mfilename('fullpath')), 'control_default_config.mat'));
if bdIsLoaded('Flight_Control')
    workspace = get_param('Flight_Control','ModelWorkspace');
    if strcmp(workspace.DataSource,'MATLAB Code'), reload(workspace); end
end
end
