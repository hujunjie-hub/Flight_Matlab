function bus = FlightPlantStateBus
%FLIGHTPLANTSTATEBUS Rigid-body state and rotor thrust for the QUAD_X4 Plant.
bus = flight_make_bus({
    'PositionNED', 3, 'double', 'm'
    'VelocityNED', 3, 'double', 'm/s'
    'QuaternionNB', 4, 'double', ''
    'BodyRateFRD', 3, 'double', 'rad/s'
    'RotorThrust', 4, 'double', 'N'});
end
