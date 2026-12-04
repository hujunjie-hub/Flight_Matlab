function bus = flight_make_bus(fields)
%FLIGHT_MAKE_BUS Create a bus from rows of name, dimensions, data type and unit.
elements(1,size(fields,1)) = Simulink.BusElement;
for k = 1:size(fields,1)
    element = Simulink.BusElement;
    element.Name = fields{k,1};
    element.Dimensions = fields{k,2};
    element.DataType = fields{k,3};
    element.Unit = fields{k,4};
    elements(k) = element;
end
bus = Simulink.Bus;
bus.Elements = elements;
end
