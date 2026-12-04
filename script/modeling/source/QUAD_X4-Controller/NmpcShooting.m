function [acceleration,valid] = NmpcShooting(position,velocity,target,seed,active,limits,weights)
%#codegen
% Fixed-size shooting, using Flight's 20 stages, 5 moves and 3 refinements.
acceleration=zeros(3,1);
valid=false;
if ~active || ~all(isfinite([position(:);velocity(:);target(:);seed(:)]))
    return
end
seed=seed(:);
moves=zeros(3,5);
[moves,ok]=projectMoves(moves,seed,limits);
if ~ok, return; end
[best,violation,gradient]=objective(position(:),velocity(:),target(:),seed,moves,limits,weights);
if ~isfinite(best), return; end
for sweep=1:3
    maximum=max(abs(gradient(:)));
    if maximum<1e-4, break; end
    scale=0.45/max(1,maximum);
    improved=false;
    for attempt=1:3
        [trial,ok]=projectMoves(moves-scale*gradient,seed,limits);
        if ok
            [cost,v,g]=objective(position(:),velocity(:),target(:),seed,trial,limits,weights);
            feasible=v<=0.001;
            bestFeasible=violation<=0.001;
            if isfinite(cost) && ((feasible==bestFeasible && cost<best) || (feasible && ~bestFeasible))
                moves=trial;
                best=cost;
                violation=v;
                gradient=g;
                improved=true;
                break
            end
        end
        scale=0.5*scale;
    end
    if ~improved, break; end
end
if violation<=0.001
    acceleration=moves(:,1);
    valid=true;
end
end

function [moves,ok]=projectMoves(moves,seed,L)
previous=seed;
ok=true;
for k=1:5
    lo=max(L(2:4),previous-L(8:10)*L(1));
    hi=min(L(5:7),previous+L(8:10)*L(1));
    if any(lo>hi), ok=false; return; end
    base=min(max(previous,lo),hi);
    trial=min(max(moves(:,k),lo),hi);
    if forceAllowed(trial,L)
        moves(:,k)=trial;
    elseif forceAllowed(base,L)
        low=0; high=1;
        moves(:,k)=base;
        for i=1:8
            middle=0.5*(low+high);
            candidate=base+middle*(trial-base);
            if forceAllowed(candidate,L)
                low=middle;
                moves(:,k)=candidate;
            else
                high=middle;
            end
        end
    else
        ok=false;
        return
    end
    previous=moves(:,k);
end
end

function result=forceAllowed(a,L)
down=L(11)-a(3);
horizontal=sum(a(1:2).^2);
forceSquared=horizontal+down*down;
result=down>0 && horizontal<=L(14)*down*down && ...
    forceSquared>=L(12)^2 && forceSquared<=L(13)^2;
end

function [cost,violation,gradient]=objective(position,velocity,goal,seed,moves,L,W)
dt=L(1);
gravity=[0;0;L(11)];
thrustAlpha=dt/(dt+0.04);
directionAlpha=dt/(dt+0.06);
stateMin=L(15:20);
stateMax=L(21:26);
cost=0;
violation=0;
gradient=zeros(3,5);
commandDirection=zeros(3,5);
commandThrust=zeros(1,5);
gradP=zeros(3,20);
gradV=zeros(3,20);
directions=zeros(3,20);
lengths=zeros(1,20);
thrusts=zeros(1,20);
thrust=norm(seed-gravity);
if thrust<0.1, cost=Inf; return; end
direction=(seed-gravity)/thrust;
previous=seed;
for k=1:5
    a=moves(:,k);
    force=a-gravity;
    commandThrust(k)=norm(force);
    if commandThrust(k)<0.1, cost=Inf; return; end
    commandDirection(:,k)=force/commandThrust(k);
    slew=a-previous;
    cost=cost+sum(W(13:15).*(a.^2)+W(16:18).*(slew.^2));
    change=2*W(16:18).*slew;
    gradient(:,k)=change+2*W(13:15).*a;
    if k>1, gradient(:,k-1)=gradient(:,k-1)-change; end
    previous=a;
end
for k=1:20
    move=min(k,5);
    thrust=thrust+thrustAlpha*(commandThrust(move)-thrust);
    direction=direction+directionAlpha*(commandDirection(:,move)-direction);
    lengths(k)=norm(direction);
    if lengths(k)<0.1, cost=Inf; return; end
    direction=direction/lengths(k);
    accel=thrust*direction+gravity;
    position=position+dt*velocity+0.5*dt^2*accel;
    velocity=velocity+dt*accel;
    error=[position-goal;velocity];
    state=[position;velocity];
    outside=state-min(max(state,stateMin),stateMax);
    q=W(1:6);
    if k==20, q=W(7:12); end
    cost=cost+sum(q.*(error.^2)+500*(outside.^2));
    violation=max(violation,max(abs(outside)));
    g=2*q.*error+1000*outside;
    gradP(:,k)=g(1:3);
    gradV(:,k)=g(4:6);
    directions(:,k)=direction;
    thrusts(k)=thrust;
end
padj=zeros(3,1);
vadj=zeros(3,1);
dadj=zeros(3,1);
tadj=0;
for k=20:-1:1
    move=min(k,5);
    padj=padj+gradP(:,k);
    vadj=vadj+gradV(:,k);
    aadj=0.5*dt^2*padj+dt*vadj;
    vadj=vadj+dt*padj;
    d=directions(:,k);
    dadj=dadj+thrusts(k)*aadj;
    tadj=tadj+dot(aadj,d);
    v=(dadj-d*dot(dadj,d))/lengths(k);
    commandAdj=directionAlpha*v;
    dadj=(1-directionAlpha)*v;
    u=commandDirection(:,move);
    gradient(:,move)=gradient(:,move)+thrustAlpha*tadj*u+ ...
        (commandAdj-u*dot(commandAdj,u))/commandThrust(move);
    tadj=(1-thrustAlpha)*tadj;
end
end
