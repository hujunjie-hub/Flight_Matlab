function [next,nextTimes,nextConfidence] = LandDwell(desired,evidence,confidence,nowUs,values,times,priorConfidence)
%#codegen
% values: state, candidate, revision, evidence mask, stable duration (ms).
% times: state-since, candidate-since. Both are FCU monotonic microseconds.
next=values(:);
nextTimes=times(:);
nextConfidence=priorConfidence;
if next(1)==1 && desired~=1
    next(1)=uint32(0);
    nextTimes(1)=nowUs;
    next(3)=nextRevision(next(3));
    next(4:5)=uint32(0);
    nextConfidence=single(0);
end
if desired==0
    if next(1)~=0, next(3)=nextRevision(next(3)); end
    next(1:2)=uint32(0);
    next(4)=uint32(evidence);
    next(5)=uint32(0);
    nextTimes(:)=nowUs;
    nextConfidence=confidence;
    return
end
if desired~=next(2)
    next(2)=uint32(desired);
    nextTimes(2)=nowUs;
end
if desired~=next(1)
    dwell=uint64(200000);
    if desired==1, dwell=uint64(2000000); end
    if elapsed(nowUs,nextTimes(2))<dwell
        if desired==1
            % Contact is advisory until the LANDED dwell completes.
            if next(1)~=0
                next(1)=uint32(0);
                nextTimes(1)=nowUs;
                next(3)=nextRevision(next(3));
            end
            next(4)=uint32(1);
            next(5)=uint32(0);
            nextConfidence=single(0.5);
        end
        return
    end
    next(1)=uint32(desired);
    nextTimes(1)=nextTimes(2);
    next(3)=nextRevision(next(3));
end
next(4)=uint32(evidence);
ms=idivide(elapsed(nowUs,nextTimes(1)),uint64(1000),'floor');
next(5)=uint32(bitand(ms,uint64(4294967295)));
nextConfidence=confidence;
end

function revision=nextRevision(value)
if value==intmax('uint32')
    revision=uint32(0);
else
    revision=value+uint32(1);
end
end

function dt=elapsed(nowUs,since)
if nowUs>=since
    dt=nowUs-since;
else
    dt=bitcmp(since)+nowUs+uint64(1);
end
end
