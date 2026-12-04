function build_flight_mex
%BUILD_FLIGHT_MEX Build the MATLAB gateways for the current firmware SIL.
root = flight_startup;
mexSource = fullfile(root,'lib','sil');
mexFolder = fullfile(root,'work','mex');
assert(isfile(fullfile(mexFolder,'fmt_flight_runtime.dll')), ...
    'Flight:RuntimeMissing','Run script/simulation/sil/build_flight_runtime.ps1 before building the MEX gateways.');
sources = {'plant/fmt_ground_sfun','plant/fmt_rigid_sfun','plant/fmt_normalize_sfun', ...
    'fmt_flight_sfun','fmt_plant_sensors_sfun'};
for k = 1:numel(sources)
    mex('-R2018a','-silent',fullfile(mexSource,[sources{k} '.c']),'-outdir',mexFolder);
end
generate_parameters;
end
