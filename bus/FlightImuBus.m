function bus=FlightImuBus
%FLIGHTIMUBUS Epoch, angular rate and specific force at the IMU in FRD.
bus=flight_make_bus({'Time',1,'double','s'; 'RateFRD',3,'double','rad/s'; ...
    'SpecificForceFRD',3,'double','m/s^2'; 'Valid',1,'double',''});
end
