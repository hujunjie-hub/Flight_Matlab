function [status,result,mask,written] = X4Allocate(inv,eff,w,lo,hi,collective,previous,originPolicy)
%#codegen
% result = motor, achieved wrench, residual wrench, roll/pitch, thrust, yaw.
% originPolicy 0: limited solve, 1: retry about previous, 2: previous only.
status=int32(-3);
result=zeros(15,1,'single');
mask=uint32(0);
written=false;
if originPolicy~=2
    [status,result,mask,written]=limited(inv,eff,w,lo,hi,collective);
    if status~=-3 || originPolicy~=1, return; end
end
if ~all(isfinite(previous)) || any(previous<lo) || any(previous>hi), return; end
base=applyEffectiveness(eff,previous);
if base(1)<collective(1) || base(1)>collective(2), return; end
[status,shifted,shiftedMask]=limited(inv,eff,w-base,lo-previous,hi-previous,collective-base(1));
if status~=0, return; end
result=shifted;
result(1:4)=result(1:4)+previous;
result(5:8)=result(5:8)+base;
result(9:12)=result(5:8)-w;
result(14)=single(1);
if abs(w(1))>single(1e-9), result(14)=result(5)/w(1); end
mask=shiftedMask;
written=true;
end

function [status,result,mask,written]=limited(inv,eff,w,lo,hi,collective)
status=int32(-1);
result=zeros(15,1,'single');
mask=uint32(0);
written=false;
if ~all(isfinite(w)) || ~all(isfinite(collective)) || collective(1)>collective(2), return; end
status=int32(-3);
if ~all(isfinite(lo)) || ~all(isfinite(hi)) || any(lo>hi), return; end
A=zeros(14,3);
b=zeros(14,1);
for i=1:4
    upper=2*i-1;
    lower=upper+1;
    A(upper,:)=[double(inv(i,2)*w(2)+inv(i,3)*w(3)),double(inv(i,1)),double(inv(i,4)*w(4))];
    A(lower,:)=-A(upper,:);
    b(upper)=double(hi(i));
    b(lower)=-double(lo(i));
end
A(9,1)=1; b(9)=1;
A(10,1)=-1;
A(11,3)=1; b(11)=1;
A(12,3)=-1;
A(13,2)=1; b(13)=double(collective(2));
A(14,2)=-1; b(14)=-double(collective(1));
point=[1;double(w(1));1];
if ~feasible(A,b,point)
    [ok,scale,minThrust,maxThrust]=projectAllocation(A,b);
    if ~ok
        scale=1;
        [ok,minThrust,maxThrust]=collectiveBounds(A,b,scale);
        if ~ok
            scale=-1;
            for i=1:12
                for j=i+1:13
                    for k=j+1:14
                        [solved,x]=solve3(A([i j k],:),b([i j k]));
                        if solved && feasible(A,b,x) && x(1)>scale, scale=x(1); end
                    end
                end
            end
            if scale<0, return; end
            scale=min(1,max(0,scale));
            [ok,minThrust,maxThrust]=collectiveBounds(A,b,scale);
            if ~ok, status=int32(-5); return; end
        end
    end
    thrust=min(maxThrust,max(minThrust,double(w(1))));
    low=0; high=1;
    status=int32(-5);
    for i=1:8
        rhs=b(i)-A(i,1)*scale-A(i,2)*thrust;
        if A(i,3)>1e-12
            high=min(high,rhs/A(i,3));
        elseif A(i,3)<-1e-12
            low=max(low,rhs/A(i,3));
        elseif rhs< -1e-6
            return
        end
    end
    if low>high+1e-6, return; end
    point=[scale;thrust;min(1,max(0,high))];
    if ~feasible(A,b,point), return; end
end

written=true;
result(13)=single(point(1));
result(14)=single(1);
result(15)=single(point(3));
if abs(w(1))>single(1e-9), result(14)=single(point(2)/double(w(1))); end
for i=1:4
    row=2*i-1;
    motor=single(A(row,1)*point(1)+A(row,2)*point(2)+A(row,3)*point(3));
    result(i)=motor;
    if motor<lo(i)-single(1e-5) || motor>hi(i)+single(1e-5)
        status=int32(-5); return
    end
    if abs(motor-lo(i))<single(1e-5) || abs(motor-hi(i))<single(1e-5)
        mask=bitor(mask,bitshift(uint32(1),i-1));
    end
end
result(5:8)=applyEffectiveness(eff,result(1:4));
result(9:12)=result(5:8)-w;
status=int32(0);
end

function wrench=applyEffectiveness(eff,motor)
wrench=zeros(4,1,'single');
for i=1:4
    for j=1:4, wrench(i)=wrench(i)+eff(i,j)*motor(j); end
end
end

function [solved,x]=solve3(a,b)
m=[a,b(:)];
x=zeros(3,1);
solved=false;
for i=1:3
    p=i;
    for j=i+1:3
        if abs(m(j,i))>abs(m(p,i)), p=j; end
    end
    if abs(m(p,i))<1e-12, return; end
    for k=i:4
        swap=m(p,k); m(p,k)=m(i,k); m(i,k)=swap;
    end
    divisor=m(i,i);
    for k=i:4, m(i,k)=m(i,k)/divisor; end
    for j=1:3
        if j~=i
            factor=m(j,i);
            for k=i:4, m(j,k)=m(j,k)-factor*m(i,k); end
        end
    end
end
x=m(:,4);
solved=true;
end

function ok=feasible(a,b,x)
ok=true;
for i=1:14
    if a(i,1)*x(1)+a(i,2)*x(2)+a(i,3)*x(3)>b(i)+1e-7
        ok=false;
        return
    end
end
end

function [ok,low,high]=collectiveBounds(a,b,scale)
low=1e100;
high=-1e100;
for i=1:14
    for j=i+1:14
        determinant=a(i,2)*a(j,3)-a(i,3)*a(j,2);
        if abs(determinant)<1e-12, continue; end
        bi=b(i)-a(i,1)*scale;
        bj=b(j)-a(j,1)*scale;
        point=[scale;(bi*a(j,3)-bj*a(i,3))/determinant;(a(i,2)*bj-a(j,2)*bi)/determinant];
        if feasible(a,b,point)
            low=min(low,point(2));
            high=max(high,point(2));
        end
    end
end
ok=low<=high;
end

function [ok,scale,minimum,maximum]=projectAllocation(a,b)
ok=false; scale=1; minimum=0; maximum=0;
lower=zeros(5,3); upper=zeros(5,3);
lower(1,1)=-b(14);
upper(1,1)=b(13);
yawLower=zeros(26,2);
yawUpper=zeros(26,2);
yawUpper(1,1)=1;
nl=1; nu=1;
rpLo=0; rpHi=1;
for i=1:4
    row=2*i-1;
    if a(row,2)<=1e-8, return; end
    share=1/a(row,2);
    lower(i+1,:)=[-b(row+1)*share,-a(row,1)*share,-a(row,3)*share];
    upper(i+1,:)=lower(i+1,:);
    upper(i+1,1)=b(row)*share;
end
for i=1:5
    for j=1:5
        dr=lower(i,2)-upper(j,2);
        dy=lower(i,3)-upper(j,3);
        rhs=upper(j,1)-lower(i,1);
        if dy>1e-12
            nu=nu+1;
            yawUpper(nu,:)=[rhs/dy,-dr/dy];
        elseif dy< -1e-12
            nl=nl+1;
            yawLower(nl,:)=[rhs/dy,-dr/dy];
        else
            [fits,rpLo,rpHi]=intersectAxis(dr,rhs,rpLo,rpHi);
            if ~fits, return; end
        end
    end
end
for i=1:nl
    for j=1:nu
        [fits,rpLo,rpHi]=intersectAxis(yawLower(i,2)-yawUpper(j,2), ...
            yawUpper(j,1)-yawLower(i,1),rpLo,rpHi);
        if ~fits, return; end
    end
end
scale=min(1,max(0,rpHi));
yawLo=0; yawHi=1;
for i=1:nl, yawLo=max(yawLo,yawLower(i,1)+yawLower(i,2)*scale); end
for i=1:nu, yawHi=min(yawHi,yawUpper(i,1)+yawUpper(i,2)*scale); end
if yawLo>yawHi+1e-10, return; end
yawHi=max(yawLo,yawHi);
minimum=collectiveExtreme(lower,scale,yawLo,yawHi,true);
maximum=collectiveExtreme(upper,scale,yawLo,yawHi,false);
if minimum>maximum+1e-8, return; end
maximum=max(minimum,maximum);
ok=true;
end

function [ok,lo,hi]=intersectAxis(coefficient,rhs,lo,hi)
if coefficient>1e-12
    hi=min(hi,rhs/coefficient);
elseif coefficient< -1e-12
    lo=max(lo,rhs/coefficient);
elseif rhs< -1e-10
    ok=false; return
end
ok=lo<=hi+1e-10;
end

function extreme=collectiveExtreme(planes,scale,lo,hi,lower)
base=planes(:,1)+planes(:,2)*scale;
slope=planes(:,3);
extreme=combine(envelope(base+slope*lo,lower),envelope(base+slope*hi,lower),lower);
for i=1:5
    for j=i+1:5
        delta=slope(i)-slope(j);
        if abs(delta)<1e-12, continue; end
        yaw=(planes(j,1)-planes(i,1)+(planes(j,2)-planes(i,2))*scale)/delta;
        if yaw<=lo || yaw>=hi, continue; end
        extreme=combine(extreme,envelope(base+slope*yaw,lower),lower);
    end
end
end

function value=envelope(x,lower)
if lower, value=max(x); else, value=min(x); end
end

function value=combine(a,b,lower)
if lower, value=min(a,b); else, value=max(a,b); end
end
