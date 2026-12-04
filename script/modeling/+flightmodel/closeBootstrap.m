function closeBootstrap(folder,originalPath)
%CLOSEBOOTSTRAP Release the temporary models used to author a main diagram.
models=find_system('Type','block_diagram');
for k=1:numel(models)
    if strcmpi(fileparts(get_param(models{k},'FileName')),folder)
        close_system(models{k},0);
    end
end
path(originalPath);
end
