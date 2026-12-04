function [motor, achievedTorque, residual] = AllocateX4(collective,tau,previous,enabled,reseed,geometricInverse,effectiveness,limits)
%#codegen
motor = zeros(4,1);
achievedTorque = zeros(3,1);
residual = zeros(3,1);
if ~enabled || ~isfinite(collective) || ~all(isfinite(tau))
    return
end
lo=limits(1:4);
hi=limits(5:8);
slew=limits(9:12);
if ~reseed
    lo=max(lo,previous(:)-slew);
    hi=min(hi,previous(:)+slew);
end

% Keep collective feasible and scale the differential request about it.
share = geometricInverse(:,1);
delta = geometricInverse(:,2:4)*tau(:);
base = min(max(collective,max(lo./share)),min(hi./share))*share;
scale = 1;
if all(lo <= hi) && all(base >= lo) && all(base <= hi)
    for k=1:4
        if delta(k)>0, scale=min(scale,(hi(k)-base(k))/delta(k)); end
        if delta(k)<0, scale=min(scale,(lo(k)-base(k))/delta(k)); end
    end
    motor = base+max(scale,0)*delta;
else
    motor = min(max(geometricInverse*[collective;tau(:)],lo),hi);
end
achieved = effectiveness*motor;
achievedTorque = achieved(2:4);
residual = achievedTorque-tau(:);
end
