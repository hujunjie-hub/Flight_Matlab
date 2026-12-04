function [status,step,segment,localSeconds]=ReferenceGrid(offsets,count,times,stepHint,action)
%#codegen
% The anchor is offsets(1). segment is the zero-based left knot.
status=int32(-1);
step=uint32(0);
segment=uint32(0);
localSeconds=single(0);
if stepHint==0
    if count~=24 || offsets(1)~=0, return; end
    step=offsets(2);
    if step~=20000 && step~=40000, return; end
    for i=1:24
        if offsets(i+1)~=uint32(i)*step, return; end
    end
else
    step=stepHint;
    if step~=20000 && step~=40000, return; end
    if count==0 || count>24, return; end
end
if action==0
    status=int32(0);
    return
end
if times(2)<times(1), return; end
offset=times(2)-times(1);
horizon=uint64(step)*uint64(count);
if offset>horizon
    status=int32(-10);
    return
end
if offset==horizon
    segment=uint32(count)-uint32(1);
else
    segment=uint32(idivide(offset,uint64(step),'floor'));
end
knot=uint64(offsets(double(segment)+1));
if offset>=knot
    localUs=offset-knot;
else
    localUs=bitcmp(knot)+offset+uint64(1);
end
localSeconds=single(localUs)*single(1e-6);
status=int32(0);
end
