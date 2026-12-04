function bus = FlightDirectiveBus
%FLIGHTDIRECTIVEBUS Control target, permit and published FMS status.
bus = flight_make_bus({
    'TargetNED', 3, 'double', 'm'
    'TargetYaw', 1, 'double', 'rad'
    'ControlPermit', 1, 'boolean', ''
    'ArmState', 1, 'double', ''
    'FlightMode', 1, 'double', ''
    'LandedState', 1, 'double', ''
    'AckState', 1, 'double', ''
    'ReasonCode', 1, 'double', ''
    'LastCommand', 1, 'double', ''});
end
