function [root,variants,selection] = flight_startup(refreshBuses,overrides,options)
%FLIGHT_STARTUP Resolve the selected implementations and shared Bus types.
arguments
    refreshBuses (1,1) logical = false
    overrides (1,1) struct = struct
    options.Release (1,1) logical = false
end
persistent activeSelection activeVariants addedVariantPaths
root = fileparts(fileparts(mfilename('fullpath')));
if options.Release
    removePaths(addedVariantPaths);
    activeSelection = [];
    activeVariants = [];
    addedVariantPaths = strings(1,0);
    variants = [];
    selection = [];
    return
end
shared = {'script','script/codegen','script/modeling','script/simulation','bus','simulation','lib', ...
    'model/FMS','model/Controller','model/Plant','model/INS','utils/log_parser','tests/mbd', ...
    'simulation/sil','script/simulation/sil','work/mex'};
addPaths(fullfile(root,shared));
if isempty(activeSelection) || nargin >= 2
    requested = flight_simulation_profile;
    for module = string(fieldnames(overrides)).'
        assert(isfield(requested,module),'Flight:ProfileModule','Unknown module %s.',module);
        requested.(module) = string(overrides.(module));
    end
    folders = struct;
    entries = struct('FMS','fms_model_init.m','Controller','controller_model_init.m', ...
        'Plant','plant_model_init.m','INS','ins_model_init.m');
    for module = string(fieldnames(requested)).'
        variant = requested.(module);
        assert(isscalar(variant) && ~isempty(regexp(variant,'^[A-Za-z0-9][A-Za-z0-9_-]*$','once')), ...
            'Flight:ProfileVariant','Invalid implementation folder for %s.',module);
        folders.(module) = fullfile(root,'model',module,variant);
        assert(isfile(fullfile(folders.(module),entries.(module))),'Flight:ProfileVariant', ...
            'Implementation lacks %s: %s',entries.(module),folders.(module));
    end
    if ~isempty(activeSelection) && ~isequal(activeSelection,requested)
        closeFlightModels(root);
        removePaths(addedVariantPaths);
        addedVariantPaths = strings(1,0);
    end
    activeSelection = requested;
    activeVariants = folders;
end
folders = string(struct2cell(activeVariants)).';
added = addPaths([folders; fullfile(folders,'components')]);
addedVariantPaths = unique([addedVariantPaths added],'stable');
variants = activeVariants;
selection = activeSelection;
flight_bus_definitions(refreshBuses);
end

function added = addPaths(folders)
folders = reshape(string(folders),1,[]);
onPath = lower(split(string(path),pathsep));
added = folders(isfolder(folders) & ~ismember(lower(folders),onPath));
% Add in the same order as individual addpath calls, with later folders preferred.
if ~isempty(added)
    priorityOrder = cellstr(fliplr(added));
    addpath(priorityOrder{:});
end
end

function removePaths(folders)
folders = string(folders);
onPath = lower(split(string(path),pathsep));
present = cellstr(folders(ismember(lower(folders),onPath)));
if ~isempty(present), rmpath(present{:}); end
end

function closeFlightModels(root)
loaded = string(find_system('Type','block_diagram'));
loaded = reshape(loaded,1,[]);
paths = strings(size(loaded));
for k = 1:numel(loaded)
    paths(k) = get_param(loaded(k),'FileName');
end
prefixes = [string(fullfile(root,'model')) string(fullfile(root,'simulation')) string(fullfile(root,'lib'))]+filesep;
models = loaded(startsWith(paths,prefixes,'IgnoreCase',true));
dirty = models(arrayfun(@(name) strcmp(get_param(name,'Dirty'),'on'),models));
assert(isempty(dirty),'Flight:UnsavedVariant', ...
    'Save these models before changing the simulation profile: %s',strjoin(dirty,', '));
order = unique(["MILSIM" "DataSIM" "Flight_MBDCore" models],'stable');
for name = order(ismember(order,models))
    if bdIsLoaded(name), close_system(name,0); end
end
end
