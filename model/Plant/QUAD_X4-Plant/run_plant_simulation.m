function out = run_plant_simulation(time,motorDemandN,options)
%RUN_PLANT_SIMULATION Apply open-loop rotor thrust commands to the QUAD_X4 Plant.
arguments
    time (:,1) double {mustBeReal,mustBeFinite}
    motorDemandN (:,4) double {mustBeReal,mustBeFinite,mustBeNonnegative}
    options.Parameters (1,1) struct = struct
    options.Environment (1,1) struct = struct
end
flight_startup;
config = plant_simulation_data(options.Parameters);
stepIndex = time / config.PlantStepS;
assert(numel(time)>=2 && time(1)==0 && all(diff(time)>0) && ...
    all(abs(stepIndex-round(stepIndex))<=1e-8) && size(motorDemandN,1)==numel(time), ...
    'Flight:PlantInputTime','Supply an N-by-4 command and increasing Plant sample times starting at zero.');

environment = struct('WindNED',[0 0 0],'ForceNED',[0 0 0],'MomentFRD',[0 0 0], ...
    'GroundEnabled',0,'DragEnabled',1,'RotorEffectiveness',ones(1,4));
for name = string(fieldnames(options.Environment)).'
    assert(isfield(environment,name),'Flight:PlantEnvironment','Unknown environment field %s.',name);
    value = options.Environment.(name);
    validateattributes(value,{'double'},{'vector','numel',numel(environment.(name)),'real','finite'});
    environment.(name) = value(:).';
end
for name = string(fieldnames(environment)).'
    environment.(name) = sampleSignal(repmat(environment.(name),numel(time),1),time);
end
inputs = Simulink.SimulationData.Dataset;
inputs = inputs.addElement(struct('MotorDemand',sampleSignal(motorDemandN,time)),'Actuator');
inputs = inputs.addElement(environment,'Environment');
in = Simulink.SimulationInput('FMT_QuadPlant');
in = in.setExternalInput(inputs);
in = in.setModelParameter('StopTime',num2str(time(end),17),'SaveOutput','on', ...
    'SaveFormat','Dataset','ReturnWorkspaceOutputs','on');
in = in.setVariable('PlantParameters',config.PlantParameters,Workspace='FMT_PlantRHS');
in = in.setVariable('MotorKf',config.MotorKf,Workspace='FMT_PlantRHS');
in = in.setVariable('MotorTau',config.MotorTau,Workspace='FMT_PlantRHS');
out = sim(in);
end

function signal = sampleSignal(values,time)
signal = setinterpmethod(timeseries(values,time),'zoh');
end
