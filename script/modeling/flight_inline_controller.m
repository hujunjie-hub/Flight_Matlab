function flight_inline_controller(model)
%FLIGHT_INLINE_CONTROLLER Fold bootstrap models into the controller diagram.
flightmodel.inlineReferences(model,model);
blocks=find_system(model,'SearchDepth',1,'BlockType','SubSystem');
for k=1:numel(blocks), flightmodel.inlineReferences(model,blocks{k}); end

names={'Flight_ReferenceGrid','Flight_ReferenceCurve','Flight_X4Inverse'};
group='FirmwareAlgorithms';
groupIds=fmt_edit(model,'root',{struct('op','add_block','type','SubSystem', ...
    'name',group,'ref','firmware','params',struct('Commented','on'))},'incremental');
items=cellfun(@(name) struct('op','add_block','type','SubSystem', ...
    'name',name),names,'UniformOutput',false);
fmt_edit(model,groupIds.firmware,items,'full');
for k=1:numel(names)
    flightmodel.Graph.copyModel(names{k},[model '/' group '/' names{k}]);
end
flightmodel.organizeController(model);
assert(isempty(find_system(model,'BlockType','ModelReference')),'Flight:ControllerReferences', ...
    'The controller must contain all of its algorithm diagrams.');
result=char(model_check(model,'root','["all"]'));
assert(contains(result,'status: healthy'),'Flight:MbdStructure','%s',result);
end
