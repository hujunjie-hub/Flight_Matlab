function [wrench,gap,normal]=PlantGroundContact(x,env,p)
%#codegen
R=plantRotation(x);
validatePlantEnvironment(env);
validatePlantParameters(p);
wrench=zeros(6,1);
gap=Inf;
normal=0;
for corner=0:3
    lever=[p(20)+(2*double(bitget(uint8(corner),1))-1)*p(24); ...
           p(21)+(2*double(bitget(uint8(corner),2))-1)*p(25);p(22)];
    velocityBody=cross(x(11:13),lever);
    down=x(3);
    for j=1:3
        down=down+R(3,j)*lever(j);
    end
    clearance=p(19)-down;
    gap=min(gap,clearance);
    if env(10)==0 || clearance>0, continue; end
    velocity=x(4:6);
    for i=1:3
        for j=1:3
            velocity(i)=velocity(i)+R(i,j)*velocityBody(j);
        end
    end
    reaction=0.25*max(0,-p(17)*clearance+p(18)*velocity(3));
    friction=-p(26)*reaction/max(hypot(velocity(1),velocity(2)),0.05);
    forceNED=[friction*velocity(1);friction*velocity(2);-reaction];
    force=zeros(3,1);
    for i=1:3
        force(i)=R(1,i)*forceNED(1)+R(2,i)*forceNED(2)+R(3,i)*forceNED(3);
    end
    torque=cross(lever,force);
    wrench=wrench+[force;torque];
    normal=normal+reaction;
end
assert(all(isfinite(wrench)) && isfinite(gap) && isfinite(normal) && normal>=0,'Invalid Plant ground contact output.');
end
