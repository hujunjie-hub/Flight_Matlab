function folder=sourceFolder(root,variantFolder)
%SOURCEFOLDER Locate the authoring templates for a selected implementation.
folder=fullfile(variantFolder,'source');
if ~isfolder(folder)
    [~,name]=fileparts(variantFolder);
    folder=fullfile(root,'script','modeling','source',name);
end
end
