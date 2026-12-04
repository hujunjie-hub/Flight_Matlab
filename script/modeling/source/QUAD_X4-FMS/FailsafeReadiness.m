function q=FailsafeReadiness(f,t)
%#codegen
% f: latched, armed, landed, attitude invalid, new control for binding,
% severe fault, actuator fault, failed control, control present, full DOF,
% established control link, RC seen, RC fresh, critical energy,
% current mode capable, return rejected, mission rejected, degraded input,
% pilot owns, current descent, return ready, land ready, attitude ready.
% t: now, arming start, first-reference timeout, reference rebind deadline.
q=false(7,1);
q(1)=f(1)~=0;
if q(1) || f(2)==0, return; end
q(5)=f(5)~=0;
deadline=t(4);
if q(5), deadline=uint64(0); end
window=t(3);
if window==0 || window>200000, window=uint64(100000); end
if t(1)>=t(2)
    age=t(1)-t(2);
else
    age=bitcmp(t(2))+t(1)+uint64(1);
end
pending=f(11)==0 && age<=window;
unavailable=(f(9)~=0 && (f(8)~=0 || (~pending && f(10)==0))) || ...
    (f(9)==0 && ~pending && t(1)>=deadline && (f(11)~=0 || f(3)==0));
q(2)=f(6)~=0 || (f(3)==0 && f(4)~=0) || f(7)~=0 || unavailable;
q(6)=f(12)==0 || f(13)==0;
q(3)=q(6) || f(14)~=0 || f(15)==0 || f(16)~=0 || f(17)~=0;
q(4)=f(18)~=0;
q(7)=f(20)~=0 && f(15)~=0;
end
