function organizeFms(model)
%ORGANIZEFMS Keep flight decisions and firmware Stateflow charts in one SLX.
import flightmodel.Graph
flightmodel.inlineReferences(model,model,{'Flight_LandDetector'});
group='FirmwareAlgorithms';
if getSimulinkBlockHandle([model '/' group])<0
    names={'Flight_OperatorAuthority','Flight_FailsafeDecision'};
    ids=fmt_edit(model,'root',{Graph.block('SubSystem',group,'firmware', ...
        struct('Commented','on'))},'incremental');
    items=cellfun(@(name) Graph.block('SubSystem',name,name,struct),names,'UniformOutput',false);
    children=fmt_edit(model,ids.firmware,items,'full');
    for k=1:numel(names)
        path=Simulink.ID.getFullName([model ':' extractAfter(children.(names{k}),'blk_')]);
        Graph.copyModel(names{k},path);
    end
end
Graph.group(model,'LandingDetection',{'LandObservations','LandedDetector','MonotonicSimTime', ...
    'LandedStateMemory','LandedTimeMemory','LandedConfidenceMemory','LandOutputs', ...
    'LandStateForFMS','LandDiagnostics'});
Graph.group(model,'ModeAndDirective',{'OperationVector','DefaultYaw','FlightModeAndCommands', ...
    'FlightStatusFields','PriorFlightMode','DirectiveFields'});
Graph.labelGroupPorts(model,'LandingDetection',{'LandStateForFMS','Outport',1,'LandedState'});
Graph.labelGroupPorts(model,'ModeAndDirective',{
    'DirectiveFields','Outport',1,'Directive';
    'PriorFlightMode','Outport',1,'PreviousFlightMode'});
end
