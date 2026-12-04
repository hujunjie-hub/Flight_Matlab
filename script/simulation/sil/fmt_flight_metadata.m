function meta = fmt_flight_metadata
%FMT_FLIGHT_METADATA Load the contract metadata emitted with the runtime DLL.
root = flight_startup;
file = fullfile(root,'work','mex','flight_build.json');
assert(isfile(file),'Flight:RuntimeMissing', ...
    'Run script/simulation/sil/build_flight_runtime.ps1 to build the Flight SIL DLL and contract metadata.');
meta = jsondecode(fileread(file));
end
