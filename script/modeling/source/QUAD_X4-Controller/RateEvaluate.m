function [torque,nextDerivative,rateError,integral] = RateEvaluate( ...
    desired,measured,previousMeasured,derivative,integralState,correction,reseed,p)
%#codegen
dt=p(1);
measured=measured(:);
rateError=desired(:)-measured;
integral=integralState(:);
if reseed
    nextDerivative=zeros(3,1);
    integral=zeros(3,1);
else
    alpha=exp(-2*pi*p(17)*dt);
    nextDerivative=alpha*derivative(:)+(1-alpha)*(measured-previousMeasured(:))/dt;
end
torque=p(5:7).*rateError+integral-p(8:10).*nextDerivative+correction(:);
end
