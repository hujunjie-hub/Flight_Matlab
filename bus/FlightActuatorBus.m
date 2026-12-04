function bus = FlightActuatorBus
%FLIGHTACTUATORBUS Four applied rotor thrust commands at the Plant input.
bus = flight_make_bus({'MotorDemand', 4, 'double', 'N'});
end
