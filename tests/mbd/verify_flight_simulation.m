function report = verify_flight_simulation(recording)
%VERIFY_FLIGHT_SIMULATION Check the nominal MBD closed loop and data replay.
arguments
    recording (1,1) string = ""
end
if strlength(recording)==0
    recording=string([tempname '.mat']);
    cleanup=onCleanup(@() removeTemporaryRecording(recording)); %#ok<NASGU>
end
mil=run_flight_simulation("MILSIM",recording);
replay=run_flight_simulation("DataSIM",recording);
for port=1:3
    live=mil.yout.getElement(port).Values;
    replayed=replay.yout.getElement(port).Values;
    assert(isequal(live.Time,replayed.Time) && isequaln(flight_signal_rows(live),flight_signal_rows(replayed)), ...
        'Flight:MbdReplayMismatch','Replay differs at output port %d.',port);
end
liveFusion=flight_signal_rows(mil.yout.getElement(7).Values);
replayedFusion=flight_signal_rows(replay.yout.getElement(4).Values);
assert(isequal(liveFusion,replayedFusion) && all(liveFusion(end,1:5)>0), ...
    'Flight:KfGinsAiding','The live and replayed filter should accept updates from every enabled input.');
status=flight_signal_rows(mil.yout.getElement(2).Values);
demand=flight_signal_rows(mil.yout.getElement(1).Values);
state=flight_signal_rows(mil.yout.getElement(4).Values);
navigation=flight_signal_rows(mil.yout.getElement(5).Values);
codes=[1 3 4 2];
acks=zeros(size(codes));
for k=1:numel(codes)
    row=find(status(:,6)==codes(k),1,'last');
    if ~isempty(row), acks(k)=status(row,4); end
end
report=struct('duration_s',mil.tout(end),'simulation_samples',numel(mil.tout), ...
    'peak_height_m',max(-state(:,3)),'final_height_m',-state(end,3), ...
    'command_codes',codes,'command_ack',acks,'final_arm_state',status(end,1), ...
    'final_motor_demand_n',demand(end,:),'replay_exact',true, ...
    'fusion_counts',liveFusion(end,:), ...
    'nav_peak_position_error_m',max(vecnorm(navigation(:,1:3)-state(:,1:3),2,2)));
assert(all(acks==3) && status(end,1)==0 && all(demand(end,:)==0), ...
    'Flight:MbdCommandCompletion','Command ACKs %s. Expected completed commands and zero final demand.',mat2str(acks));
assert(report.peak_height_m>=1.65 && report.peak_height_m<=2.45 && ...
    abs(report.final_height_m)<0.08 && all(isfinite(state(:))), ...
    'Flight:MbdNominalEnvelope','Peak height %.3f m, final height %.3f m.', ...
    report.peak_height_m,report.final_height_m);

perturbed=mbd_input("DataSIM",recording);
raw=perturbed{3};
baroOutlier=abs(raw.Time-0.2)<1e-9;
raw.Data(baroOutlier,23)=raw.Data(baroOutlier,23)+100;
raw.Data(:,30)=0;
perturbed{3}=raw;
in=Simulink.SimulationInput('DataSIM');
in=in.setExternalInput(perturbed).setModelParameter('StopTime','0.3');
perturbedOutput=sim(in);
perturbedCounts=flight_signal_rows(perturbedOutput.yout.getElement(4).Values);
nominalBefore=mil.tout<=0.3+eps;
nominalCounts=liveFusion(find(nominalBefore,1,'last'),:);
assert(perturbedCounts(end,4)==nominalCounts(4)-1 && perturbedCounts(end,5)==0 && ...
       perturbedCounts(end,6)>nominalCounts(6), ...
    'Flight:KfGinsAidingGate','A pressure outlier should be rejected and disabled MAG should not update.');
report.baro_outlier_rejected=true;
report.mag_disable_honored=true;
data=mbd_input("DataSIM",recording);
nav=data{1};
faultTime=6;
nav.Data(nav.Time>=faultTime,15)=0;
data{1}=nav;
sensors=data{3};
sensors.Data(sensors.Time>=faultTime,8)=0;
data{3}=sensors;
in=Simulink.SimulationInput('DataSIM');
in=in.setExternalInput(data).setModelParameter('StopTime','6.2');
fault=sim(in);
force=fault.yout.getElement(1).Values;
samples=flight_signal_rows(force);
before=force.Time>=faultTime-0.10 & force.Time<faultTime;
after=force.Time>=faultTime+0.04;
assert(any(samples(before,:)>0,'all') && all(samples(after,:)==0,'all'), ...
    'Flight:MbdNavigationFault','Navigation loss did not revoke motor demand within two FMS ticks.');
report.nav_fault_stops_demand=true;
disp(report);
end

function removeTemporaryRecording(file)
if isfile(file), delete(file); end
end
