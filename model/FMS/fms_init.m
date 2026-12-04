function config=fms_init
%FMS_INIT Initialize the FMS implementation selected by the simulation profile.
flight_startup;
config=fms_model_init;
end
