function output = generate_flight_mbd_code(output,options)
%GENERATE_FLIGHT_MBD_CODE Export C from the currently saved Stateflow/Simulink models.
arguments
    output (1,1) string = ""
    options.PackageFirmware (1,1) logical = true
    options.SynchronizedOnly (1,1) logical = false
end
[root,~,selection]=flight_startup;
firmware=fullfile(root,'script','codegen','firmware');
manifest=jsondecode(fileread(fullfile(firmware,'ports.json')));
ports=manifest.ports;
stock=selection.FMS=="QUAD_X4-FMS" && selection.Controller=="QUAD_X4-Controller";
if strlength(output)==0
    target="arm_stm32";
    if ~stock, target=selection.FMS+"_"+selection.Controller; end
    output=fullfile(root,'work','mbd_codegen',target);
end
if ~isfolder(output),mkdir(output);end
[ok,attr]=fileattrib(output);
assert(ok,'Flight:MbdOutput','Cannot resolve the generated code directory.');
output=string(attr.Name);
old=Simulink.fileGenControl('getConfig');
restore=onCleanup(@()Simulink.fileGenControl('setConfig','config',old)); %#ok<NASGU>
Simulink.fileGenControl('set','CacheFolder',fullfile(output,'cache'), ...
    'CodeGenFolder',output,'createDir',true);
models=manifest.entryModels(:);
if stock || options.PackageFirmware || options.SynchronizedOnly
    portModels=cellfun(@(names)names(:),{ports.models},'UniformOutput',false);
    if options.SynchronizedOnly
        models=vertcat(portModels{:});
    else
        models=unique([vertcat(portModels{:});manifest.supportModels(:);models],'stable');
    end
end
for index=1:numel(models)
    name=models{index};
    temporary = loadModuleExport(name,output,selection);
    if temporary, closeExport = onCleanup(@()close_system(name,0)); end
    load_system(name);
    assert(strcmp(get_param(name,'Dirty'),'off'),'Flight:MbdUnsaved', ...
        'Save %s to use the edited model as the code generation source.',name);
    assert(strcmp(get_param(name,'SystemTargetFile'),'ert.tlc'),'Flight:MbdERT', ...
        '%s must use the Embedded Coder ERT target.',name);
    slbuild(name);
    assert(isfile(fullfile(output,[name '_ert_rtw'],[name '.c'])), ...
        'Flight:MbdCodeMissing','Generated C is missing for %s.',name);
    clear closeExport
end
if options.PackageFirmware
    for port=1:numel(ports)
        exportPort(firmware,output,ports(port));
    end
end
fprintf('Generated %d Flight model targets in %s\n',numel(models),output);
end

function temporary = loadModuleExport(name,output,selection)
control={
    'Flight_NMPC','PositionLoop_20ms/NMPC20ms','0.02';
    'Flight_RateADRC','BodyRateLoop_1ms/RateObserver','0.001';
    'Flight_X4Demand','MotorAllocation/X4_ControlAllocation','0.001';
    'Flight_X4Allocation','MotorAllocation/X4_ControlAllocation/X4Allocator','0.001';
    'Flight_X4Inverse','FirmwareAlgorithms/Flight_X4Inverse','0.001';
    'Flight_ReferenceGrid','FirmwareAlgorithms/Flight_ReferenceGrid','0.001';
    'Flight_ReferenceCurve','FirmwareAlgorithms/Flight_ReferenceCurve','0.001'};
fms={
    'Flight_LandDetector','LandingDetection/LandedDetector','0.02';
    'Flight_OperatorAuthority','FirmwareAlgorithms/Flight_OperatorAuthority','0.02';
    'Flight_FailsafeDecision','FirmwareAlgorithms/Flight_FailsafeDecision','0.02'};
temporary=false;
row=find(strcmp(control(:,1),name),1);
if ~isempty(row) && selection.Controller=="QUAD_X4-Controller"
    definition=control(row,:);
    model='Flight_Control';
else
    row=find(strcmp(fms(:,1),name),1);
    if isempty(row) || selection.FMS~="QUAD_X4-FMS", return; end
    definition=fms(row,:);
    model='Flight_FMS';
end
load_system(model);
source=[model '/' definition{2}];
handle=getSimulinkBlockHandle(source);
if handle<0 || ~strcmp(get_param(handle,'BlockType'),'SubSystem'), return; end
assert(strcmp(get_param(model,'Dirty'),'off'),'Flight:MbdUnsaved', ...
    'Save %s before exporting algorithms from it.',model);
assert(~bdIsLoaded(name),'Flight:MbdExportModelOpen','Close the standalone model %s before exporting.',name);

new_system(name);
Simulink.SubSystem.copyContentsToBlockDiagram(source,name);
config=copy(getActiveConfigSet(model));
set_param(config,'Name','FlightModuleExport','FixedStep',definition{3});
if startsWith(name,'Flight_Reference')
    set_param(config,'CodeInterfacePackaging','Reusable function', ...
        'RootIOFormat','Structure reference','SuppressErrorStatus','on','GenerateSampleERTMain','off');
end
attachConfigSet(name,config);
setActiveConfigSet(name,'FlightModuleExport');
if strcmp(name,'Flight_NMPC')
    workspace=get_param(name,'ModelWorkspace');
    controllerWorkspace=get_param(model,'ModelWorkspace');
    assignin(workspace,'MpcLimits',getVariable(controllerWorkspace,'MpcLimits'));
    assignin(workspace,'MpcWeights',getVariable(controllerWorkspace,'MpcWeights'));
end
folder=fullfile(output,'export_models');
if ~isfolder(folder), mkdir(folder); end
save_system(name,fullfile(folder,[name '.slx']));
temporary=true;
end

function exportPort(firmware,output,port)
stage=fullfile(output,'flight_ports',port.name);
if ~isfolder(stage),mkdir(stage);end
for index=1:numel(port.models)
    source=fullfile(output,[port.models{index} '_ert_rtw']);
    files=[dir(fullfile(source,'*.c'));dir(fullfile(source,'*.h'))];
    for k=1:numel(files)
        if strcmp(files(k).name,'ert_main.c'), continue; end
        copyfile(fullfile(files(k).folder,files(k).name),stage);
    end
end
copyfile(fullfile(firmware,port.template),fullfile(stage,port.source));
end
