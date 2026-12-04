function [desired,evidence,confidence] = LandEvidence(velocity,acceleration,flags)
%#codegen
% flags: contact, navigation, capability, horizontal/vertical velocity,
% vertical velocity, required capability bits, acceleration present, flight mode.
contact=flags(1);
nav=flags(2)~=0;
cap=flags(3)~=0;
velocityReady=flags(4)~=0;
verticalReady=flags(5)~=0;
requiredReady=flags(6)~=0;
accelerationReady=flags(7)~=0;
mode=flags(8);
desired=uint8(0);
evidence=uint8(0);
confidence=single(0);
vz=single(0);
vzValid=false;
groundStable=false;
if nav
    vz=velocity(3);
    vzValid=verticalReady && finiteFlight(vz);
    groundStable=vzValid && cap && accelerationReady && requiredReady && ...
        finiteFlight(velocity(1)) && finiteFlight(velocity(2)) && ...
        hypot(velocity(1),velocity(2))<=single(0.20) && abs(vz)<=single(0.15) && ...
        finiteFlight(acceleration) && abs(acceleration)<=single(0.5);
end
if contact==1 && groundStable
    desired=uint8(1); evidence=uint8(3); confidence=single(0.95);
elseif contact==2
    desired=uint8(2); evidence=uint8(1); confidence=single(0.9);
elseif vzValid && abs(vz)>single(0.3)
    desired=uint8(2); evidence=uint8(2); confidence=single(0.6);
elseif contact==1 && nav && cap && velocityReady && ...
        finiteFlight(velocity(1)) && finiteFlight(velocity(2)) && ...
        vzValid && abs(vz)<=single(0.3)
    evidence=uint8(1); confidence=single(0.5);
end
if mode==7 && desired==2 && vz>single(0.1)
    desired=uint8(4); confidence=single(0.7);
end
end

function ok=finiteFlight(value)
ok=isfinite(value);
end
