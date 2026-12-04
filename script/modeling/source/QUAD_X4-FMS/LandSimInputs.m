function [velocity,acceleration,flags,nowUs] = LandSimInputs(vel,acc,ready,ground,mode,seconds)
%#codegen
velocity=single(vel(:));
acceleration=single(acc);
flags=zeros(8,1,'uint8');
if ground==1
    flags(1)=uint8(1);
elseif ground==0
    flags(1)=uint8(2);
end
flags(2:7)=uint8(ready);
flags(8)=uint8(mode);
nowUs=uint64(round(seconds*1.0e6));
end
