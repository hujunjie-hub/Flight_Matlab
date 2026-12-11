function [nextSwitch,nextTime,actions] = AuthorityArbitration(nowUs,switchBits,flags,previousSwitch,previousTime,armed)
%#codegen
% flags: bench, critical energy, terminal, fresh RC, operator valid,
% requested mode ready, mission running, failsafe level, owner, obstacle recovery.
% switch state: last bits, takeover latch, pending mapped mode.
% actions: owner change (255 holds), takeover, takeover mode, mapped mode.
bits=uint32(0);
if flags(5)~=0, bits=switchBits; end
pilot=uint8(bitand(bits,uint32(15)));
edge=bitand(bits,uint32(16))~=0 && bitand(previousSwitch(1),uint32(16))==0;
fresh=flags(4)~=0;
owner=flags(9);
nextSwitch=previousSwitch;
nextTime=previousTime;
actions=uint8([255;0;0;0]);
takeover=edge && flags(2)==0 && flags(3)==0 && fresh && flags(5)~=0 && pilot>=1 && pilot<=4;

if ~armed
    if flags(1)~=0
        if takeover && flags(6)~=0
            nextSwitch(2)=uint32(1);
            nextTime(1)=nowUs;
            actions(1:3)=[uint8(1);uint8(1);pilot];
            owner=uint8(1);
        end
        if ~fresh && owner==1
            actions(1)=uint8(0);
            owner=uint8(0);
        end
        if actions(2)==0 && owner~=1
            bits=bitand(bits,bitcmp(uint32(16)));
        end
    end
    nextSwitch(1)=bits;
    nextSwitch(3)=uint32(0);
    return
end

if takeover && (flags(10)==0 || pilot~=4)
    if flags(6)~=0
        nextSwitch(2)=uint32(1);
        nextTime(1)=nowUs;
        actions(1:3)=[uint8(1);uint8(1);pilot];
        owner=uint8(1);
    end
elseif nextSwitch(2)~=0 && ~edge && fresh && flags(5)~=0 && pilot>=5
    nextSwitch(2)=uint32(0);
    owner=uint8(0);
    if flags(7)~=0, owner=uint8(2); end
    actions(1)=owner;
end

bothMapped=bitand(bitand(bits,previousSwitch(1)),uint32(32))~=0;
if owner~=1 || ~fresh || flags(8)>=2 || flags(2)~=0 || flags(3)~=0 || ~bothMapped || pilot<1 || pilot>4
    nextSwitch(3)=uint32(0);
elseif uint32(pilot)~=bitand(previousSwitch(1),uint32(15))
    nextSwitch(3)=uint32(pilot);
    nextTime(2)=nowUs;
elseif nextSwitch(3)==uint32(pilot)
    since=nextTime(2);
    if nowUs>=since
        elapsed=nowUs-since;
    else
        elapsed=bitcmp(since)+nowUs+uint64(1);
    end
    if elapsed>=uint64(150000)
        nextSwitch(3)=uint32(0);
        actions(4)=pilot;
    end
end
if ~fresh && owner==1
    actions(1)=uint8(0);
end
if ~fresh, bits=bitand(bits,bitcmp(uint32(32))); end
nextSwitch(1)=bits;
end
