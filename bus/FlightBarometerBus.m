function bus=FlightBarometerBus
%FLIGHTBAROMETERBUS Pressure altitude relative to the navigation origin.
bus=flight_make_bus({'RelativeHeight',1,'double','m'; 'Std',1,'double','m'; 'Valid',1,'double',''});
end
