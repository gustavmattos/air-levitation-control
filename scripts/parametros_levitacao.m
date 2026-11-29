function p=parametros_levitacao
p=struct('a',.025,'rhoa',1.184,'rhob',10.4,'k',.22,'g',9.81);
p.alpha=3*p.rhoa/(4*p.a*p.rhob);p.beta=p.rhoa*p.k^2/p.rhob;
p.z0=.3;p.zcrit=4*p.a/3;p.zdobra=2*p.a;
p.c0=p.alpha*p.k^2/p.z0^2-p.beta/p.z0^3;
p.u0=sqrt(p.g/p.c0);p.udobra=sqrt(p.g/(p.alpha*p.k^2/p.zdobra^2-p.beta/p.zdobra^3));
p.Az=p.u0^2*(-2*p.alpha*p.k^2/p.z0^3+3*p.beta/p.z0^4);
p.Av=-2*p.alpha*p.k*p.u0/p.z0;p.Bu=2*p.c0*p.u0;
p.kd=15;p.kp=75;p.ki=125;p.kaw=5;
p.Kd=(p.kd+p.Av)/p.Bu;p.Kp=(p.kp+p.Az)/p.Bu;p.Ki=p.ki/p.Bu;
assert(all([p.Kd p.Kp p.Ki]>0));
assert(max(real(roots([1 p.kd p.kp p.ki])))<0);
end
