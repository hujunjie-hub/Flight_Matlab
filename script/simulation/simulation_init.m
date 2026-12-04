function config=simulation_init
%SIMULATION_INIT Read the nominal scenario settings used by MILSIM.
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
config=load(fullfile(root,'simulation','profiles','QUAD_X4','simulation_default_config.mat'));
end
