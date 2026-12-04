function organizeController(model)
%ORGANIZECONTROLLER Give each loop and allocation stage its own diagram.
import flightmodel.Graph
Graph.group(model,'PositionLoop_20ms',{'NMPC20ms','PositionError','PositionPD_Kp', ...
    'PositionPD_Kd','PDasFallback','NMPC_or_PositionPD','AccelerationEnvelope','OuterLoop20ms'});
Graph.group(model,'AttitudeCommand',{'SO3_Attitude','SO3Parameters','LastDesiredRotation', ...
    'LastDesiredBodyY','LastLogAxis'});
Graph.group(model,'ControlEnable',{'PermitAndValidAttitude','LastEnabled','ResetOnFirstEnabledTick'});
Graph.group(model,'BodyRateLoop_1ms',{'RatePID','RateObserver','AntiWindupUpdate','ObserverResetDiagnostic', ...
    'LastMeasuredBodyRate','FilteredRateDerivative','ObserverRate','ObserverDisturbance', ...
    'RateIntegral','LastAchievedTorque','RateGainsAndInertia','ObserverInertia', ...
    'ObserverBandwidth','ObserverLimit','ControlPeriod'});
Graph.group(model,'MotorAllocation',{'X4_ControlAllocation','LastMotorDemand', ...
    'X4Inverse','X4Effectiveness','PerMotorLimits'});
Graph.labelGroupPorts(model,'PositionLoop_20ms',{'OuterLoop20ms','Outport',1,'AccelerationCommandNED'});
Graph.labelGroupPorts(model,'BodyRateLoop_1ms',{'LastAchievedTorque','Inport',1,'AchievedTorque'});
Graph.labelGroupPorts(model,'ControlEnable',{
    'PermitAndValidAttitude','Inport',2,'AttitudeValid';
    'PermitAndValidAttitude','Outport',1,'Enabled';
    'ResetOnFirstEnabledTick','Outport',1,'Reseed'});
flight_controller_overview(model);
end
