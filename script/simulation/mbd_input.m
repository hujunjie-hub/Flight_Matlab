function [ds,stop] = mbd_input(entry,recording)
%MBD_INPUT Read sensor or navigation replay or create the nominal command tape.
arguments
    entry (1,1) string {mustBeMember(entry,["MILSIM","DataSIM"])}
    recording (1,1) string = ""
end
root=flight_startup;
ds=Simulink.SimulationData.Dataset;
if entry=="MILSIM"
    cfg=simulation_init;
    stop=cfg.StopTime;
    time=(0:cfg.CommandPeriod:stop)';
    values=zeros(numel(time),2);
    values(round(cfg.CommandTime/cfg.CommandPeriod)+1,:)=cfg.Commands;
    ds{1}=signal(time,values);
    return
end
if strlength(recording)==0
    recording=fullfile(root,'simulation','recordings','flight_mbd_sensor_recording.mat');
    if ~isfile(recording)
        recording=fullfile(root,'simulation','recordings','flight_mbd_recording.mat');
    end
end
file=load(recording);
assert(all(isfield(file,{'t','navigation','commandTime','commands','format'})) && ...
    any(strcmp(file.format,{'Flight-MBD-Navigation/1','Flight-MBD-Sensors/1'})), ...
    'Flight:MbdReplayFormat','Expected a Flight navigation or sensor recording.');
validateTape(file.t,file.navigation,16,0.0005,'navigation');
validateTape(file.commandTime,file.commands,2,0.02,'command');
assert(abs(file.t(end)-file.commandTime(end))<=0.02, ...
    'Flight:MbdReplayTime','Navigation and command tapes have different durations.');
ds{1}=signal(file.t,file.navigation);
ds{2}=signal(file.commandTime,file.commands);
if strcmp(file.format,'Flight-MBD-Sensors/1')
    assert(isfield(file,'sensors'),'Flight:MbdReplayFormat','The sensor recording lacks its sensor frame.');
    validateTape(file.t,file.sensors,32,0.0005,'sensor');
    assert(all(file.sensors(:,32)==1) && max(abs(file.sensors(:,1)-file.t))<1e-9 && ...
        all(ismember(file.sensors(:,[8 21 22 25 30]),[0 1]),'all'), ...
        'Flight:MbdReplaySensor','Invalid sensor epoch, validity flag or replay mode.');
    sensors=file.sensors;
else
    sensors=zeros(numel(file.t),32);
end
ds{3}=signal(file.t,sensors);
stop=file.t(end);
end

function validateTape(time,values,width,step,name)
assert(isa(time,'double') && isreal(time) && iscolumn(time) && numel(time)>1 && ...
    all(isfinite(time)) && max(abs(time-step*(0:numel(time)-1)'))<1e-9 && ...
    isa(values,'double') && isreal(values) && isequal(size(values),[numel(time),width]) && ...
    all(isfinite(values(:))),'Flight:MbdReplayShape','Invalid %s time grid or frame width.',name);
end

function ts=signal(time,values)
ts=setinterpmethod(timeseries(values,time),'zoh');
end
