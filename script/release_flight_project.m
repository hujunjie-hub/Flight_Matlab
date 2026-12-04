function release_flight_project
%RELEASE_FLIGHT_PROJECT Remove implementation paths installed at startup.
flight_startup(false,struct,Release=true);
end
