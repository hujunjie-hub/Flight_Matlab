function build_mbd_plant_models
%BUILD_MBD_PLANT_MODELS Refresh the numerical blocks from the authoring templates.
[root,variants]=flight_startup;
source=flightmodel.sourceFolder(root,variants.Plant);
gate=library.settingsLookup;
assert(gate.gatePass,'Flight:BlockPolicy','The Plant block policy did not pass.');
models={'FMT_PlantRHS','FMT_QuadPlant'};
for k=1:numel(models)
    load_system(models{k});
    assert(strcmp(get_param(models{k},'Dirty'),'off'),'Flight:MbdDirty', ...
        'Save %s before updating its blocks.',models{k});
end
flightmodel.organizePlant;
common=fileread(fullfile(source,'PlantInputChecks.m'));
installBlock('FMT_PlantRHS','GroundContactDynamics',source,'PlantGroundContact',common);
installBlock('FMT_PlantRHS','RigidBodyDynamics',source,'PlantRigidDerivative',common);
installBlock('FMT_QuadPlant','NormalizePlantQuaternion',source,'PlantNormalizeState','');
for k=1:numel(models)
    folder=fileparts(get_param(models{k},'FileName'));
    flightmodel.Graph.save(models{k},folder);
end
end

function installBlock(model,name,source,script,common)
charts=sfroot().find('-isa','Stateflow.EMChart','Name',name);
charts=charts(startsWith(string({charts.Path}),model+"/"));
assert(isscalar(charts),'Flight:PlantChart','Expected one %s chart in %s.',name,model);
charts.Script=[fileread(fullfile(source,[script '.m'])) newline common];
end
