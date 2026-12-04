function bus = FlightOperationBus
%FLIGHTOPERATIONBUS Operation request and takeoff height supplied to FMS.
bus = flight_make_bus({
    'CommandCode', 1, 'double', ''
    'TakeoffHeight', 1, 'double', 'm'});
end
