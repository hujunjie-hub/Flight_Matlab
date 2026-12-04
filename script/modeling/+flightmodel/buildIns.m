function buildIns(folder)
import flightmodel.Graph
model='Flight_KfGins';
Graph.create(model,folder);
flight_set_model_defaults(model,'kfgins_config.mat');
period='0.0005';
types={'FlightImuBus','FlightGnssBus','FlightBarometerBus','FlightMagnetometerBus'};
labels={'IMU','GNSS','Barometer','Magnetometer'};
wires={Graph.wire('sensorFrame',1,'fields',1)};
ops={Graph.settings(model,period,false),Graph.inport('RecordedSensors','sensorFrame',1,'32','double',period), ...
    Graph.block('MATLAB Function','KF_GINS_22State','nav',struct),Graph.outBus('Navigation','navout',1,'FlightNavigationBus'), ...
    Graph.outport('FusionCounts','counts',2),Graph.outport('ReplaySensorMode','mode',3), ...
    Graph.block('Demux','NavigationFields','navFields',struct('Outputs','[3 3 4 3 1 1 1]')), ...
    Graph.block('DataTypeConversion','ValidNavigation','ready',struct('OutDataTypeStr','boolean')), ...
    Graph.busCreator('NavigationBus','navBus','FlightNavigationBus',7)};
dimensions=[];
for sensor=1:numel(types)
    label=labels{sensor};
    object=feval(types{sensor});
    count=numel(object.Elements);
    ops{end+1}=Graph.busCreator([label 'Bus'],label,types{sensor},count); %#ok<AGROW>
    for field=1:count
        wires{end+1}=Graph.wire('fields',numel(dimensions)+field,label,field); %#ok<AGROW>
    end
    dimensions=[dimensions [object.Elements.Dimensions]]; %#ok<AGROW>
    wires{end+1}=Graph.wire(label,1,'nav',sensor); %#ok<AGROW>
end
ops{end+1}=Graph.block('Demux','SensorFields','fields',struct('Outputs',mat2str([dimensions 1 1])));
[parameters,parameterWires]=Graph.constantInputs('nav',6,{'OriginLLH','MagneticFieldNED','AntennaLeverFRD', ...
    'FilterLimits','InitialStd','ProcessNoise'});
ids=fmt_edit(model,'root',[ops parameters]);
chart=Graph.setScript(model,ids.nav,kfgins_block_script('KfGinsStep'));
frame=chart.find('-isa','Stateflow.Data','Name','frame');
frame.Props.Array.Size='[16 1]';
counts=chart.find('-isa','Stateflow.Data','Name','counts');
counts.Props.Array.Size='[6 1]';
count=numel(dimensions);
wires=[wires parameterWires {Graph.wire('fields',count+1,'nav',5),Graph.wire('fields',count+2,'mode',1), ...
    Graph.wire('nav',1,'navFields',1),Graph.wire('nav',2,'counts',1),Graph.wire('navFields',6,'ready',1), ...
    Graph.wire('ready',1,'navBus',6),Graph.wire('navBus',1,'navout',1)}];
for field=[1:5 7], wires{end+1}=Graph.wire('navFields',field,'navBus',field); end
Graph.connect(model,ids,wires);
Graph.save(model,folder);
end
