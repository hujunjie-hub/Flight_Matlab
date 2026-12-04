function bus = FlightEnvironmentBus
%FLIGHTENVIRONMENTBUS Wind, external wrench and simulation environment settings.
bus = flight_make_bus({
    'WindNED', 3, 'double', 'm/s'
    'ForceNED', 3, 'double', 'N'
    'MomentFRD', 3, 'double', 'N*m'
    'GroundEnabled', 1, 'double', ''
    'DragEnabled', 1, 'double', ''
    'RotorEffectiveness', 4, 'double', ''});
end
