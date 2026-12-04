function [ds, stopTime] = fmt_default_input(entry, recordingFile)
%FMT_DEFAULT_INPUT Return the MIL command tape or the selected replay tape.
root = flight_startup;
if strcmp(entry,'MILSIM')
    stopTime = 38;
    t = (0:0.0005:stopTime)';
    commands = zeros(numel(t),2);
    % One base-tick pulse per command. Wait for the firmware's landed dwell.
    commandTimes = [4.999 5.019 15 36];
    commands(round(commandTimes/0.0005)+1,:) = [1 0; 3 2; 4 0; 2 0];
    ds = Simulink.SimulationData.Dataset;
    ds{1} = sample(t,commands);
    return
end

assert(strcmp(entry,'DataSIM'),'Flight:Model','Unknown simulation entry: %s.',entry);
if nargin < 2 || strlength(recordingFile) == 0
    recordingFile = fullfile(root,'simulation','recordings','flight_sil_recording.mat');
end
data = load(recordingFile,'t','sensor','commands','revision');
assert(all(isfield(data,{'t','sensor','commands','revision'})), ...
    'Flight:ReplayFields','The recording needs t, sensor, commands, and revision.');
meta = fmt_flight_metadata;
assert(strcmp(data.revision,meta.product_contract_revision), ...
    'Flight:ReplayABI','The recording expects a different Flight contract revision.');
assert(isnumeric(data.t) && isreal(data.t) && iscolumn(data.t) && numel(data.t) > 1 && ...
    all(isfinite(data.t)) && max(abs(data.t-(0.0005*(0:numel(data.t)-1))')) < 1e-9, ...
    'Flight:ReplayTime','t must contain finite seconds on the 500 microsecond grid starting at zero.');
assert(isa(data.sensor,'double') && isreal(data.sensor) && ...
    isequal(size(data.sensor),[numel(data.t) 18]) && all(isfinite(data.sensor(:))), ...
    'Flight:ReplaySensor','sensor must contain one finite 18-element double frame per sample.');
mask = data.sensor(:,17);
assert(all(mask >= 0 & mask <= 15 & mask == floor(mask)), ...
    'Flight:ReplaySensorMask','Sensor validity masks must be integers from 0 through 15.');
assert(isa(data.commands,'double') && isreal(data.commands) && ...
    isequal(size(data.commands),[numel(data.t) 2]) && all(isfinite(data.commands(:))), ...
    'Flight:ReplayCommands','commands must contain one finite 2-element double frame per sample.');
ds = Simulink.SimulationData.Dataset;
ds{1} = sample(data.t,data.sensor);
ds{2} = sample(data.t,data.commands);
stopTime = data.t(end);
end

function signal = sample(t,data)
signal = setinterpmethod(timeseries(data,t),'zoh');
end
