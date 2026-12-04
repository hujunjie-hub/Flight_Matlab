function open_flight_controller
%OPEN_FLIGHT_CONTROLLER Open the controller selected by the active profile.
[~, variants] = flight_startup;
open_system(fullfile(variants.Controller, 'Flight_Control.slx'));
end
