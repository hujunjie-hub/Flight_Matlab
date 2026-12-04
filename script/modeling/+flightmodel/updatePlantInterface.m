function updatePlantInterface
import flightmodel.Graph
model='FMT_QuadPlant';
load_system(model);
assert(strcmp(get_param(model,'Dirty'),'off'),'Flight:MbdDirty','Save %s before changing its interface.',model);
if getSimulinkBlockHandle([model '/GroundContact'])>0, return; end
model_read(model,'root','0');
keys={'AppliedForceN','Environment','PlantState','NormalForceN','SignedGapM', ...
    'QuaternionNormBefore','ExplicitRK4Step','PlantStateRegister'};
ids=struct;
for k=1:numel(keys)
    block=find_system(model,'SearchDepth',1,'Name',keys{k});
    assert(isscalar(block),'Flight:PlantPort','Expected Plant block %s.',keys{k});
    ids.(keys{k})=['blk_' extractAfter(Simulink.ID.getSID(block{1}),':')];
end
ops={};
for name={'AppliedForceN','Environment','PlantState','NormalForceN','SignedGapM','QuaternionNormBefore'}
    ops{end+1}=struct('op','delete','target',ids.(name{1})); %#ok<AGROW>
end
ops=[ops,{Graph.inBus('Actuator','act',1,'FlightActuatorBus','0.0005'), ...
    Graph.inBus('Environment','env',2,'FlightEnvironmentBus','0.0005'), ...
    Graph.outBus('PlantState','state',1,'FlightPlantStateBus'), ...
    Graph.outBus('GroundContact','contact',2,'FlightGroundContactBus'),Graph.outport('QuaternionNormBefore','norm',3), ...
    Graph.busSelector('AppliedThrust','force','MotorDemand'),Graph.busSelector('EnvironmentFields','envFields',Graph.busFields('FlightEnvironmentBus')), ...
    Graph.block('Mux','EnvironmentVector','envVector',struct('Inputs','6')), ...
    Graph.block('Demux','StateFields','stateFields',struct('Outputs','[3 3 4 3 4]')), ...
    Graph.busCreator('PlantStateBus','stateBus','FlightPlantStateBus',5),Graph.busCreator('ContactBus','contactBus','FlightGroundContactBus',2)}];
newIds=fmt_edit(model,'root',ops,'incremental');
newIds.step=ids.ExplicitRK4Step;
newIds.register=ids.PlantStateRegister;
wires={Graph.wire('act',1,'force',1),Graph.wire('force',1,'step',2),Graph.wire('env',1,'envFields',1),Graph.wire('envVector',1,'step',3), ...
    Graph.wire('register',1,'stateFields',1),Graph.wire('stateBus',1,'state',1),Graph.wire('step',2,'norm',1), ...
    Graph.wire('step',3,'contactBus',1),Graph.wire('step',4,'contactBus',2),Graph.wire('contactBus',1,'contact',1)};
for k=1:6, wires{end+1}=Graph.wire('envFields',k,'envVector',k); end
for k=1:5, wires{end+1}=Graph.wire('stateFields',k,'stateBus',k); end
Graph.connect(model,newIds,wires);
Graph.save(model,fileparts(get_param(model,'FileName')));
end
