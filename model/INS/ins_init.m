function config = ins_init
%INS_INIT Initialize the navigation implementation selected by the profile.
flight_startup;
config = ins_model_init;
end
