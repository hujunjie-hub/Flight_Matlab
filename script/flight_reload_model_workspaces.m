function flight_reload_model_workspaces(source,models)
%FLIGHT_RELOAD_MODEL_WORKSPACES Refresh already open models using this source.
for k=1:numel(models)
    if bdIsLoaded(models{k})
        workspace=get_param(models{k},'ModelWorkspace');
        if strcmp(workspace.FileName,source)
            reload(workspace);
        end
    end
end
end
