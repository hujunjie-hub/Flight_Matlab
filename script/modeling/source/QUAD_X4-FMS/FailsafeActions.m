function actions=FailsafeActions(level,qualifiers,conditions,priorLevel)
%#codegen
% actions: level, clear rebind, record action edge, drop pilot, mode,
% latch terminal, suspend mission, revoke permit, record terminal, notify mission.
actions=zeros(10,1,'uint8');
actions(1)=level;
if qualifiers(1)
    actions(8)=uint8(1);
    return
end
actions(2)=uint8(qualifiers(5));
if level==3
    actions(6:9)=uint8(1);
    return
end
if level~=2, return; end
actions(3)=uint8(priorLevel<2);
actions(4)=uint8(qualifiers(6) && conditions(19)~=0);
if qualifiers(7), return; end
if conditions(14)==0 && conditions(16)==0 && qualifiers(6) && conditions(21)~=0
    actions(5)=uint8(6);
elseif conditions(22)~=0
    actions(5)=uint8(7);
elseif conditions(13)~=0 && conditions(19)~=0 && actions(4)==0 && conditions(23)~=0
    actions(5)=uint8(2);
else
    actions(1)=uint8(3);
    actions(6)=uint8(1);
    actions(8)=uint8(1);
end
actions(10)=uint8(1);
end
