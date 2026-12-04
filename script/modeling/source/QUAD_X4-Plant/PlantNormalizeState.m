function [state,n]=PlantNormalizeState(x)
%#codegen
n=hypot(hypot(x(7),x(8)),hypot(x(9),x(10)));
assert(all(isfinite(x)) && all(x(14:17)>=0) && isfinite(n) && n>1e-12,'Invalid Plant state after RK4.');
state=x;
state(7:10)=x(7:10)/n;
end
