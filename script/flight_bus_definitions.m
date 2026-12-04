function flight_bus_definitions(refresh)
%FLIGHT_BUS_DEFINITIONS Register the individual Bus files in the base workspace.
arguments
    refresh (1,1) logical = true
end
root = fileparts(fileparts(mfilename('fullpath')));
files = dir(fullfile(root,'bus','*Bus.m'));
registered = {};
if ~refresh
    variables = evalin('base','whos');
    registered = {variables(strcmp({variables.class},'Simulink.Bus')).name};
end
for k = 1:numel(files)
    [~,name] = fileparts(files(k).name);
    if any(strcmp(registered,name))
        continue
    end
    assignin('base',name,feval(name));
end
end
