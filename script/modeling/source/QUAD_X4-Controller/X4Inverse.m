function [ok,inverse]=X4Inverse(matrix)
%#codegen
a=[double(matrix),eye(4)];
ok=false;
inverse=zeros(4,4,'single');
for i=1:4
    p=i;
    for j=i+1:4
        if abs(a(j,i))>abs(a(p,i)), p=j; end
    end
    if abs(a(p,i))<1e-9, return; end
    swap=a(p,:); a(p,:)=a(i,:); a(i,:)=swap;
    divisor=a(i,i);
    a(i,:)=a(i,:)/divisor;
    for j=1:4
        if j~=i
            coefficient=a(j,i);
            a(j,:)=a(j,:)-coefficient*a(i,:);
        end
    end
end
inverse=single(a(:,5:8));
ok=true;
end
