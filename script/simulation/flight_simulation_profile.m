function profile = flight_simulation_profile
%FLIGHT_SIMULATION_PROFILE Select the implementation folder for each module.
profile = struct('FMS',"QUAD_X4-FMS",'Controller',"QUAD_X4-Controller", ...
    'Plant',"QUAD_X4-Plant",'INS',"KF-GINS");
end
