function [collective, rates, desired, bodyY, axis, valid] = SO3Reference(acceleration,q,yaw,previous,previousY,previousAxis,reseed,p)
%#codegen
collective = 0;
rates = zeros(3,1);
desired = eye(3);
bodyY = previousY(:);
axis = previousAxis(:);
normSquared = sum(q.*q);
valid = isfinite(normSquared) && abs(normSquared-1) <= 1e-3 && ...
    all(isfinite(acceleration)) && isfinite(yaw);
if ~valid
    return
end
q = q(:)/sqrt(normSquared);
w=q(1); x=q(2); y=q(3); z=q(4);
current = [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y); ...
           2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x); ...
           2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)];
b3 = [0;0;p(2)] - acceleration(:);
n = norm(b3);
if n < 1e-9
    valid = false;
    return
end
collective = p(1)*n;
b3 = b3/n;
b2 = cross(b3,[cos(yaw);sin(yaw);0]);
if norm(b2) < 1e-9
    b2 = bodyY - dot(bodyY,b3)*b3;
    if norm(b2) < 1e-9
        fallback = [0;1;0];
        if abs(b3(2)) > 0.9, fallback = [1;0;0]; end
        b2 = cross(b3,fallback);
    end
end
bodyY = b2/norm(b2);
desired = [cross(bodyY,b3),bodyY,b3];
relative = current.'*desired;
[error,axis] = rotationLog(relative,axis);
feedforward = zeros(3,1);
if ~reseed
    delta = rotationLog(desired.'*previous,zeros(3,1));
    feedforward = relative*(-delta/p(3));
end
limit = p(7:9);
rates = min(max(p(4:6).*error + feedforward,-limit),limit);
end

function [out,axis] = rotationLog(R,axis)
v = [R(3,2)-R(2,3);R(1,3)-R(3,1);R(2,1)-R(1,2)];
sine = 0.5*norm(v);
theta = atan2(sine,min(max((trace(R)-1)*0.5,-1),1));
if theta < 1e-6
    out = (0.5+theta*theta/12)*v;
    return
end
if pi-theta < 1e-4
    [~,k] = max(diag(R));
    direction = zeros(3,1);
    direction(k) = sqrt(max((R(k,k)+1)*0.5,0));
    for i = 1:3
        if i ~= k
            direction(i) = (R(i,k)+R(k,i))/(4*direction(k));
        end
    end
    direction = direction/norm(direction);
    signAxis = dot(direction,v);
    if abs(signAxis) < 1e-7, signAxis = dot(direction,axis); end
    if signAxis < 0, direction = -direction; end
else
    direction = v/(2*sine);
end
axis = direction;
out = direction*theta;
end
