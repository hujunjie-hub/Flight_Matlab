function config=control_init
%CONTROL_INIT Initialize the controller selected by the simulation profile.
flight_startup;
config=controller_model_init;
end
