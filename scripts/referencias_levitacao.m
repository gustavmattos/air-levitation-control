function r=referencias_levitacao(t,tipo)
t=t(:);n=numel(t);r=zeros(n,3);
switch tipo
    case 'regulacao'
        [s,ds,dds]=suave(t,5,2);r=[.25+.1*s .1*ds .1*dds];
    case 'seno'
        [s,ds,dds]=suave(t,2,3);w=2*pi*.1;f=w*(t-2);
        r=[.3+.05*s.*sin(f),.05*(ds.*sin(f)+s*w.*cos(f)), ...
            .05*(dds.*sin(f)+2*ds*w.*cos(f)-s*w^2.*sin(f))];
    case 'limites'
        [s,ds,dds]=suave(t,5,.25);r=[.15+.35*s .35*ds .35*dds];
    otherwise,r(:,1)=.3;
end
end
function [s,ds,dds]=suave(t,t0,T)
q=min(max((t-t0)/T,0),1);s=10*q.^3-15*q.^4+6*q.^5;
ds=(30*q.^2-60*q.^3+30*q.^4)/T;dds=(60*q-180*q.^2+120*q.^3)/T^2;
end
