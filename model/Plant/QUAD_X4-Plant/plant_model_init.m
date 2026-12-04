function config = plant_model_init
%PLANT_MODEL_INIT Reload the QUAD_X4 airframe and editable simulation tuning.
config = plant_simulation_data;
flight_reload_model_workspaces('plant_workspace.m',{'FMT_QuadPlant','FMT_PlantRHS'});
end
