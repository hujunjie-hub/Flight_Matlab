function config=plant_init
%PLANT_INIT Initialize the plant selected by the simulation profile.
flight_startup;
config=plant_model_init;
end
