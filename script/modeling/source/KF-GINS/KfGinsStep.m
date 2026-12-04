function [frame,counts]=KfGinsStep(imu,gnss,baro,mag,gap,origin,field,lever,limits,initialStd,noise)
%#codegen
% Streaming Flight integration of KF-GINS-Matlab, GPL-3.0. See MODIFICATIONS.md.
persistent nav kf previousImu lastGnss biasHeight initialized updates acceleration bodyRate
dtNominal=limits(1);
now=imu.Time;
if isempty(initialized)
    [kf,nav]=newState(origin,zeros(3,1),zeros(3,1),0,initialStd,noise);
    previousImu=zeros(7,1);
    lastGnss=-Inf;
    biasHeight=0;
    initialized=false;
    updates=zeros(6,1);
    acceleration=0;
    bodyRate=zeros(3,1);
end

imuValid=imu.Valid==1 && isfinite(now) && all(isfinite(imu.RateFRD)) && all(isfinite(imu.SpecificForceFRD));
posValid=gnss.PositionValid==1 && all(isfinite(gnss.PositionLLH)) && ...
    abs(gnss.PositionLLH(1))<pi/2 && abs(gnss.PositionLLH(2))<=pi && ...
    validStd(gnss.PositionStdNED) && all(gnss.PositionStdNED<=limits(4));
velValid=gnss.VelocityValid==1 && all(isfinite(gnss.VelocityNED)) && validStd(gnss.VelocityStdNED);
magValid=mag.Valid==1 && all(isfinite(mag.FieldFRD)) && validStd(mag.HeadingStd);
if ~initialized && imuValid && posValid
    force=-imu.SpecificForceFRD;
    tilt=[atan2(force(2),force(3)); atan2(-force(1),hypot(force(2),force(3))); 0];
    if magValid
        magneticNED=euler2dcm(tilt)*mag.FieldFRD;
        if hypot(magneticNED(1),magneticNED(2))>=limits(5)
            tilt(3)=wrapAngle(atan2(field(2),field(1))-atan2(magneticNED(2),magneticNED(1)));
        end
    end
    vel=zeros(3,1);
    if velValid, vel=gnss.VelocityNED; end
    pos=gnss.PositionLLH;
    [rm,rn]=getRmRn(pos(1),Param());
    pos=pos-localToGeodetic(euler2dcm(tilt)*lever,pos,rm,rn);
    [kf,nav]=newState(pos,vel,tilt,now,initialStd,noise);
    previousImu=[now;imu.RateFRD*dtNominal;imu.SpecificForceFRD*dtNominal];
    lastGnss=now;
    initialized=true;
elseif initialized && imuValid && now>previousImu(1)
    elapsed=now-previousImu(1);
    dt=min(elapsed,limits(2));
    rate=(imu.RateFRD-nav.gyrbias)./(1+nav.gyrscale);
    force=(imu.SpecificForceFRD-nav.accbias)./(1+nav.accscale);
    sample=[now;rate*dt;force*dt];
    older=previousImu;
    if elapsed>1.5*dtNominal
        % A missing increment cannot participate in the two-sample correction.
        older=[now-dt;zeros(6,1)];
    end
    nav=InsMech(nav,older,sample);
    kf=InsPropagate(nav,sample,dt,kf,noise(1));
    kf.P=(kf.P+kf.P')/2;
    previousImu=sample;
    updates(1)=updates(1)+1;
end

if initialized && imuValid
    wgs=Param();
    lat=nav.pos(1);
    earth=[wgs.WGS84_WIE*cos(lat);0;-wgs.WGS84_WIE*sin(lat)];
    transport=[nav.vel(2)/(nav.Rn+nav.pos(3));-nav.vel(1)/(nav.Rm+nav.pos(3)); ...
        -nav.vel(2)*tan(lat)/(nav.Rn+nav.pos(3))];
    rate=(imu.RateFRD-nav.gyrbias)./(1+nav.gyrscale);
    if posValid
        dr=diag([nav.Rm+nav.pos(3),(nav.Rn+nav.pos(3))*cos(lat),-1]);
        difference=nav.pos-gnss.PositionLLH;
        difference(2)=wrapAngle(difference(2));
        antenna=nav.cbn*lever;
        H=zeros(3,22);
        H(:,1:3)=eye(3);
        H(:,7:9)=skew(antenna);
        [kf,nav,biasHeight,ok]=update(kf,nav,biasHeight,H,dr*difference+antenna,gnss.PositionStdNED,11.3448667);
        updates(2)=updates(2)+double(ok);
        updates(6)=updates(6)+double(~ok);
        if ok, lastGnss=now; end
    end
    if velValid
        antenna=nav.cbn*lever;
        twist=nav.cbn*cross(rate,lever);
        prediction=nav.vel+twist-cross(earth+transport,antenna);
        H=zeros(3,22);
        H(:,4:6)=eye(3);
        H(:,7:9)=skew(twist)-skew(earth+transport)*skew(antenna);
        H(:,10:12)=-nav.cbn*skew(lever);
        H(:,16:18)=H(:,10:12)*diag(rate);
        [kf,nav,biasHeight,ok]=update(kf,nav,biasHeight,H,prediction-gnss.VelocityNED,gnss.VelocityStdNED,11.3448667);
        updates(3)=updates(3)+double(ok);
        updates(6)=updates(6)+double(~ok);
    end
    if baro.Valid==1 && isfinite(baro.RelativeHeight) && validStd(baro.Std)
        H=zeros(1,22);
        H(3)=-1;
        H(22)=-1;
        residual=nav.pos(3)-origin(3)+biasHeight-baro.RelativeHeight;
        [kf,nav,biasHeight,ok]=update(kf,nav,biasHeight,H,residual,baro.Std,6.6348966);
        updates(4)=updates(4)+double(ok);
        updates(6)=updates(6)+double(~ok);
    end
    if magValid
        earthField=nav.cbn*mag.FieldFRD;
        horizontal=earthField(1)^2+earthField(2)^2;
        if horizontal>=limits(5)^2
            residual=wrapAngle(atan2(earthField(2),earthField(1))-atan2(field(2),field(1)));
            H=zeros(1,22);
            H(7:9)=[-earthField(2),earthField(1),0]*skew(earthField)/horizontal;
            [kf,nav,biasHeight,ok]=update(kf,nav,biasHeight,H,residual,mag.HeadingStd,6.6348966);
            updates(5)=updates(5)+double(ok);
            updates(6)=updates(6)+double(~ok);
        end
    end
    bodyRate=(imu.RateFRD-nav.gyrbias)./(1+nav.gyrscale)-nav.cbn'*(earth+transport);
    localAcceleration=nav.cbn*((imu.SpecificForceFRD-nav.accbias)./(1+nav.accscale));
    acceleration=localAcceleration(3)+nav.gravity;
end

[rm,rn]=getRmRn(origin(1),Param());
pos=nav.pos-origin;
pos(2)=wrapAngle(pos(2));
position=[(rm+origin(3))*pos(1);(rn+origin(3))*cos(origin(1))*pos(2);-pos(3)];
ground=gap<=limits(6) && gap>=limits(7) && abs(nav.vel(3))<=limits(8);
ready=initialized && isfinite(now) && now-previousImu(1)<=limits(2) && now-lastGnss<=limits(3);
frame=[position;nav.vel;nav.qbn;bodyRate;double(ground);double(ready);acceleration];
counts=updates;
end

function [kf,nav]=newState(position,velocity,attitude,time,std,noise)
cfg=struct('initpos',position,'initvel',velocity,'initatt',attitude,'starttime',time, ...
    'initposstd',std(1:3),'initvelstd',std(4:6),'initattstd',std(7:9), ...
    'initgyrbiasstd',std(10:12),'initaccbiasstd',std(13:15), ...
    'initgyrscalestd',std(16:18),'initaccscalestd',std(19:21), ...
    'initgyrbias',zeros(3,1),'initaccbias',zeros(3,1), ...
    'initgyrscale',zeros(3,1),'initaccscale',zeros(3,1), ...
    'corrtime',noise(1),'accvrw',noise(2),'gyrarw',noise(3), ...
    'gyrbiasstd',noise(4),'accbiasstd',noise(5),'gyrscalestd',noise(6),'accscalestd',noise(7), ...
    'barostd',std(22),'baropsd',noise(8));
[kf,nav]=Initialize(cfg);
end

function [kf,nav,bias,accepted]=update(kf,nav,bias,H,residual,std,gate)
R=diag(std.^2);
S=H*kf.P*H'+R;
[L,failed]=chol((S+S')/2,'lower');
accepted=false;
if failed~=0, return; end
% Coder represents a failed factorization as a partial matrix. A successful
% factor has the same fixed dimensions as the innovation covariance.
dimension=size(H,1);
L=reshape(L,dimension,dimension);
normalized=L\residual;
if ~all(isfinite(normalized)) || normalized'*normalized>gate, return; end
K=(L'\(L\(H*kf.P)))';
I=eye(22)-K*H;
P=I*kf.P*I'+K*R*K';
P=(P+P')/2;
[~,failed]=chol(P);
if failed~=0 || ~all(isfinite(P(:))), return; end
kf.P=P;
kf.x=reshape(K*residual,22,1);
bias=bias+kf.x(22);
[kf,nav]=ErrorFeedback(kf,nav);
accepted=true;
end

function ok=validStd(std)
ok=all(isfinite(std)) && all(std>0);
end

function value=wrapAngle(value)
value=atan2(sin(value),cos(value));
end

function delta=localToGeodetic(position,origin,rm,rn)
delta=[position(1)/(rm+origin(3));position(2)/((rn+origin(3))*cos(origin(1)));-position(3)];
end
