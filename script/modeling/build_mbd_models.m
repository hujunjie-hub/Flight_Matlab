function build_mbd_models(stage)
%BUILD_MBD_MODELS Build Flight model artifacts from their authoring templates.
arguments
    stage (1,1) string {mustBeMember(stage,["all","ports","land","x4","authority","failsafe", ...
        "reference","fms","control","ins","core","entries","plant_interface","bus_models"])} = "all"
end
[root,variants,selection]=flight_startup;
gate=library.settingsLookup;
assert(gate.gatePass,'Flight:BlockPolicy','The model block policy did not pass.');

flightmodel.buildFms(stage,root,variants.FMS);
flightmodel.buildController(stage,root,variants.Controller,selection.Controller=="QUAD_X4-Controller");
if selection.Plant=="QUAD_X4-Plant" && any(stage==["all","plant_interface","bus_models"])
    flightmodel.updatePlantInterface;
end
if any(stage==["all","ins","bus_models"])
    flightmodel.buildIns(variants.INS);
end
flightmodel.buildSimulation(stage,root);
end
