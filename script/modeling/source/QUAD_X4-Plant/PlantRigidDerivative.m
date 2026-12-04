function dx=PlantRigidDerivative(x,rotor,ground,env,p)
%#codegen
R=plantRotation(x);
validatePlantEnvironment(env);
validatePlantParameters(p);
assert(all(isfinite(rotor)) && all(isfinite(ground)),'Invalid Plant wrench.');
J=reshape(p(2:10),3,3);
for i=1:3
    for j=i+1:3
        J(i,j)=0.5*(J(i,j)+J(j,i));
        J(j,i)=J(i,j);
    end
end
omega=x(11:13);
dx=zeros(13,1);
dx(1:3)=x(4:6);
momentum=zeros(3,1);
for i=1:3
    force=env(3+i);
    for j=1:3
        force=force+R(i,j)*(rotor(j)+ground(j));
    end
    if env(11)==1
        force=force-p(12+i)*(x(3+i)-env(i));
    end
    dx(3+i)=force/p(1);
    momentum(i)=J(i,1)*omega(1)+J(i,2)*omega(2)+J(i,3)*omega(3);
end
dx(6)=dx(6)+p(23);
w=x(7); qx=x(8); qy=x(9); qz=x(10);
wx=omega(1); wy=omega(2); wz=omega(3);
dx(7)=-0.5*(qx*wx+qy*wy+qz*wz);
dx(8)=0.5*(w*wx+qy*wz-qz*wy);
dx(9)=0.5*(w*wy+qz*wx-qx*wz);
dx(10)=0.5*(w*wz+qx*wy-qy*wx);
rhs=rotor(4:6)+ground(4:6)+env(7:9)-p(16)*omega-cross(omega,momentum);
l00=sqrt(J(1,1));
l10=J(2,1)/l00;
l20=J(3,1)/l00;
l11=sqrt(J(2,2)-l10*l10);
l21=(J(3,2)-l20*l10)/l11;
l22=sqrt(J(3,3)-l20*l20-l21*l21);
y0=rhs(1)/l00;
y1=(rhs(2)-l10*y0)/l11;
y2=(rhs(3)-l20*y0-l21*y1)/l22;
dx(13)=y2/l22;
dx(12)=(y1-l21*dx(13))/l11;
dx(11)=(y0-l10*dx(12)-l20*dx(13))/l00;
assert(all(isfinite(dx)),'Invalid Plant rigid-body derivative.');
end
