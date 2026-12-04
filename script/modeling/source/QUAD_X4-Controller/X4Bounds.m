function [w,lo,hi,collective,previousMotor,policy,inv,eff] = X4Bounds(collectiveDemand,tau,previous,reseed,geometricInverse,effectiveness,limits)
%#codegen
w=single([collectiveDemand;tau(:)]);
lo=single(limits(1:4));
hi=single(limits(5:8));
collective=[sum(lo,'native');sum(hi,'native')];
previousMotor=single(previous(:));
policy=uint8(0);
if ~reseed
    slew=single(limits(9:12));
    lo=max(lo,previousMotor-slew);
    hi=min(hi,previousMotor+slew);
    policy=uint8(1);
end
inv=single(geometricInverse);
eff=single(effectiveness);
end
