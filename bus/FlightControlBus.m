function bus = FlightControlBus
%FLIGHTCONTROLBUS Motor thrust demands and controller diagnostics.
bus = flight_make_bus({
    'MotorDemand', 4, 'double', 'N'
    'DesiredBodyRate', 3, 'double', 'rad/s'
    'AllocationResidual', 3, 'double', 'N*m'});
end
