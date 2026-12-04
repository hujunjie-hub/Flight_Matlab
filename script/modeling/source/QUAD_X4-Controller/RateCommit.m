function integral = RateCommit(prior,error,residual,enabled,p)
%#codegen
if enabled
    limit=p(14:16);
    next=prior(:)+p(1)*(p(11:13).*error(:)+p(18:20).*residual(:));
    integral=min(max(next,-limit),limit);
else
    integral=zeros(3,1);
end
end
