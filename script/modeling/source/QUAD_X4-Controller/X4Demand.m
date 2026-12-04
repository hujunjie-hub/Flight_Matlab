function [motor,achievedTorque,residual,valid] = X4Demand(status,result,enabled)
%#codegen
valid=enabled && status==0;
motor=zeros(4,1);
achievedTorque=zeros(3,1);
residual=zeros(3,1);
if valid
    motor=double(result(1:4));
    achievedTorque=double(result(6:8));
    residual=double(result(10:12));
end
end
