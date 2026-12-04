function bus = FlightGroundContactBus
%FLIGHTGROUNDCONTACTBUS Ground reaction and signed minimum clearance.
bus = flight_make_bus({
    'NormalForce', 1, 'double', 'N'
    'SignedGap', 1, 'double', 'm'});
end
