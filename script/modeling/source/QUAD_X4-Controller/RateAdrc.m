function [nextRate,nextDisturbance,correction,resetApplied] = RateAdrc(measured,rate,disturbance,achieved,inertia,bandwidth,limit,dt,reset)
%#codegen
nextRate=double(single(measured(:)));
nextDisturbance=zeros(3,1);
resetApplied=true(3,1);
bw=single(bandwidth);
h=single(dt);
if ~reset
    for axis=1:3
        j=single(inertia(axis));
        d=single(disturbance(axis));
        w=single(rate(axis));
        innovation=single(measured(axis))-w;
        updatedRate=w+h*((single(achieved(axis))+d)/j+2*bw*innovation);
        updatedDisturbance=d+h*j*bw*bw*innovation;
        if isfinite(updatedRate) && isfinite(updatedDisturbance)
            bound=single(limit(axis));
            nextRate(axis)=double(updatedRate);
            nextDisturbance(axis)=double(min(max(updatedDisturbance,-bound),bound));
            resetApplied(axis)=false;
        end
    end
end
correction=-nextDisturbance;
end
