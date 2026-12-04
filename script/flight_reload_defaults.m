function config=flight_reload_defaults(file,models)
%FLIGHT_RELOAD_DEFAULTS Load the MAT file and refresh already open models.
config=load(file);
flight_reload_model_workspaces(file,models);
end
