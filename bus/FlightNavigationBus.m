function bus = FlightNavigationBus
%FLIGHTNAVIGATIONBUS Navigation state and validity used by FMS and Control.
bus = flight_make_bus({
    'PositionNED', 3, 'double', 'm'
    'VelocityNED', 3, 'double', 'm/s'
    'QuaternionNB', 4, 'double', ''
    'BodyRateFRD', 3, 'double', 'rad/s'
    'GroundContact', 1, 'double', ''
    'NavigationReady', 1, 'boolean', ''
    'AccelerationDown', 1, 'double', 'm/s^2'});
end
