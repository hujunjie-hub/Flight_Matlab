function [out,inputs] = run_flight_simulation(entry,recording)
%RUN_FLIGHT_SIMULATION Execute the editable FMS and Control models.
arguments
    entry (1,1) string {mustBeMember(entry,["MILSIM","DataSIM"])} = "MILSIM"
    recording (1,1) string = ""
end
flight_startup;
[inputs,stop]=mbd_input(entry,recording);
in=Simulink.SimulationInput(char(entry));
in=in.setExternalInput(inputs);
in=in.setModelParameter('StopTime',num2str(stop,17));
out=sim(in);
if entry=="MILSIM" && strlength(recording)>0
    nav=out.yout.getElement(5).Values;
    t=nav.Time;
    navigation=flight_signal_rows(nav);
    commandTime=inputs{1}.Time;
    commands=inputs{1}.Data;
    sensors=flight_signal_rows(out.yout.getElement(6).Values);
    format='Flight-MBD-Sensors/1';
    save(recording,'t','navigation','sensors','commandTime','commands','format','-v7');
end
end
