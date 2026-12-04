function [status,point,coefficients,written]=ReferenceCurve(left,right,masks,timing,action)
%#codegen
% Knot vectors contain position, velocity, acceleration, yaw, yaw rate.
status=int32(-1);
point=zeros(11,1,'single');
coefficients=zeros(3,6,'single');
written=false;
if action~=0
    if any(bitand(masks,uint32(31))~=31), return; end
    if ~all(isfinite(left)) || ~all(isfinite(right))
        status=int32(-5);
        return
    end
end
if action==2
    status=int32(0);
    return
end
h=timing(1);
s=timing(2);
h2=h*h; h3=h2*h; h4=h3*h; h5=h4*h;
for j=1:3
    p0=left(j); v0=left(j+3); a0=left(j+6);
    p1=right(j); v1=right(j+3); a1=right(j+6);
    d=(p1-p0)-h*v0-single(0.5)*h*h*a0;
    v=v1-v0-h*a0;
    ac=a1-a0;
    c0=p0; c1=v0; c2=single(0.5)*a0;
    c3=single(10)*d/h3-single(4)*v/h2+ac/(single(2)*h);
    c4=-single(15)*d/h4+single(7)*v/h3-ac/h2;
    c5=single(6)*d/h5-single(3)*v/h4+ac/(single(2)*h*h*h);
    coefficients(j,:)=[c0 c1 c2 c3 c4 c5];
    point(j)=((((c5*s+c4)*s+c3)*s+c2)*s+c1)*s+c0;
    point(j+3)=(((single(5)*c5*s+single(4)*c4)*s+single(3)*c3)*s+single(2)*c2)*s+c1;
    point(j+6)=((single(20)*c5*s+single(12)*c4)*s+single(6)*c3)*s+single(2)*c2;
end
if action==0
    status=int32(0);
    return
end
dy=wrappedDifference(right(10)-left(10));
z=s/h;
w0=left(11); w1=right(11);
point(10)=left(10)+(single(3)*z*z-single(2)*z*z*z)*dy+ ...
    (z-single(2)*z*z+z*z*z)*h*w0+(-z*z+z*z*z)*h*w1;
point(11)=(single(6)*z-single(6)*z*z)*dy/h+ ...
    (single(1)-single(4)*z+single(3)*z*z)*w0+(-single(2)*z+single(3)*z*z)*w1;
written=true;
status=int32(0);
if ~all(isfinite(point)), status=int32(-5); end
end

function dy=wrappedDifference(delta)
period=single(6.28318530718);
if coder.target('MATLAB')
    twice=rem(double(delta),2*double(period));
    base=rem(twice,double(period));
    half=double(period)/2;
    if abs(base)>half || (abs(base)==half && abs(twice)>double(period))
        base=base-sign(base)*double(period);
    end
    dy=single(base);
else
    coder.cinclude('<math.h>');
    dy=single(0);
    dy=coder.ceval('remainderf',delta,period);
end
end
