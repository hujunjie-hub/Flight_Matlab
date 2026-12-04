function flight_set_model_defaults(model,file)
%FLIGHT_SET_MODEL_DEFAULTS Point a model at its module's workspace source.
workspace=get_param(model,'ModelWorkspace');
if endsWith(file,'.m')
    workspace.DataSource='MATLAB File';
else
    workspace.DataSource='MAT-File';
end
workspace.FileName=file;
reload(workspace);
end
