function config = fms_model_init
%FMS_MODEL_INIT Load the QUAD_X4 FMS settings.
config = flight_reload_defaults('fms_default_config.mat',{'Flight_FMS'});
end
