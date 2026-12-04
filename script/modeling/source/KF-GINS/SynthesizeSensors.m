function frame=SynthesizeSensors(state,gap,time,origin,field,lever,periods,enabled,gpsPositionStd,gpsVelocityStd,baroMag)
%#codegen
% Deterministic calibrated sensor observations at the Flight sample rates.
persistent previousVelocity lastImu velocityDerivative heldImu
if isempty(lastImu)
    previousVelocity=zeros(3,1);
    lastImu=-1;
    velocityDerivative=zeros(3,1);
    heldImu=zeros(6,1);
end
position=state(1:3);
velocity=state(4:6);
rotation=quat2dcm(state(7:10));
rate=state(11:13);
wgs=Param();
[rm,rn]=getRmRn(origin(1),wgs);
dr=[rm+origin(3);(rn+origin(3))*cos(origin(1));-1];
pos=origin+position./dr;
earth=[wgs.WGS84_WIE*cos(pos(1));0;-wgs.WGS84_WIE*sin(pos(1))];
transport=[velocity(2)/(rn+pos(3));-velocity(1)/(rm+pos(3));-velocity(2)*tan(pos(1))/(rn+pos(3))];

imuTick=due(time,periods(1));
if imuTick
    if lastImu>=0 && time>lastImu
        velocityDerivative=(velocity-previousVelocity)/(time-lastImu);
    end
    previousVelocity=velocity;
    lastImu=time;
    gravity=[0;0;getGravity(pos)];
    forceNED=velocityDerivative-gravity+cross(2*earth+transport,velocity);
    heldImu=[rate+rotation'*(earth+transport);rotation'*forceNED];
end

antenna=rotation*lever;
gpsPosition=origin+(position+antenna)./dr;
gpsVelocity=velocity+rotation*cross(rate,lever);
gpsTick=due(time,periods(2));
baroTick=due(time,periods(3));
magTick=due(time,periods(4));
height=-position(3)+baroMag(3);
magnetic=rotation'*field;

frame=[time;heldImu;double(imuTick && enabled(1)); ...
    gpsPosition;gpsVelocity;gpsPositionStd;gpsVelocityStd; ...
    double(gpsTick && enabled(2));double(gpsTick && enabled(3)); ...
    height;baroMag(1);double(baroTick && enabled(4)); ...
    magnetic;baroMag(2);double(magTick && enabled(5));gap;1];
end

function active=due(time,period)
active=abs(time-round(time/period)*period)<1e-8;
end
