function bus=FlightMagnetometerBus
%FLIGHTMAGNETOMETERBUS Calibrated magnetic field in microtesla and heading uncertainty.
bus=flight_make_bus({'FieldFRD',3,'double','uT'; 'HeadingStd',1,'double','rad'; 'Valid',1,'double',''});
end
