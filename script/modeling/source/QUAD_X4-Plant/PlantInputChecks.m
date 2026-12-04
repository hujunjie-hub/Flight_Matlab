function R=plantRotation(x)
n=hypot(hypot(x(7),x(8)),hypot(x(9),x(10)));
assert(all(isfinite(x)) && all(x(14:17)>=0) && isfinite(n) && n>1e-12,'Invalid Plant state.');
w=x(7)/n; a=x(8)/n; b=x(9)/n; c=x(10)/n;
R=[1-2*(b*b+c*c),2*(a*b-w*c),2*(a*c+w*b); ...
   2*(a*b+w*c),1-2*(a*a+c*c),2*(b*c-w*a); ...
   2*(a*c-w*b),2*(b*c+w*a),1-2*(a*a+b*b)];
end

function validatePlantEnvironment(env)
assert(all(isfinite(env)) && all(env(10:11)==0 | env(10:11)==1) && ...
    all(env(12:15)>=0 & env(12:15)<=1),'Invalid Plant environment.');
end

function validatePlantParameters(p)
J=reshape(p(2:10),3,3);
scale=1e-10*max(1,max(abs(J(:))));
assert(all(isfinite(p)) && max(abs(J-J.'),[],'all')<=scale && ...
    all(p([1 11 12 17 23])>0) && all(p([13:16 18 24:26])>=0),'Invalid Plant parameters.');
J=0.5*(J+J.');
a=J(1,1); b=J(2,1); c=J(3,1); d=J(2,2); e=J(3,2); f=J(3,3);
minor=a*d-b*b;
determinant=a*(d*f-e*e)-b*(b*f-c*e)+c*(b*e-c*d);
assert(a>0 && minor>0 && determinant>0 && isfinite(minor) && isfinite(determinant),'Plant inertia must be positive definite.');
end
