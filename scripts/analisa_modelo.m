function a=analisa_modelo
raiz=fileparts(fileparts(mfilename('fullpath')));p=parametros_levitacao;
z=linspace(p.zcrit+1e-6,1.35,30000)';c=p.alpha*p.k^2./z.^2-p.beta./z.^3;
u=sqrt(p.g./c);faz=u.^2.*(-2*p.alpha*p.k^2./z.^3+3*p.beta./z.^4);
fav=-2*p.alpha*p.k.*u./z;
a=struct('parametros',p,'z',z,'u',u,'fz',faz,'fv',fav,'estavel',z>p.zdobra);
a.autovalores_nominais=eig([0 1;p.Az p.Av]);
ae=[0 1 0;0 0 1;-p.ki -p.kp -p.kd];
P=reshape(-(kron(eye(3),ae')+kron(ae',eye(3)))\reshape(eye(3),9,1),3,3);
P=(P+P')/2;assert(min(eig(P))>0);assert(norm(ae'*P+P*ae+eye(3))<1e-8);a.P_erro=P;
f=@(x,v,q)p.alpha*(v-p.k*q/x)^2-p.beta*q^2/x^3-p.g;
h=1e-6;num=[(f(p.z0+h,0,p.u0)-f(p.z0-h,0,p.u0))/(2*h), ...
    (f(p.z0,h,p.u0)-f(p.z0,-h,p.u0))/(2*h), ...
    (f(p.z0,0,p.u0+h)-f(p.z0,0,p.u0-h))/(2*h)];
assert(max(abs(num-[p.Az p.Av p.Bu]))<1e-6);
a.conferencia_jacobiana=num;
a.dulac='B(z)=exp(-2*alpha*z); div(B*f)=-2*alpha*k*u0*exp(-2*alpha*z)/z < 0 para z>0,u0>0';
tab=table(z,u,faz,fav,z>p.zdobra,'VariableNames',{'z_m','u_eq','f_z','f_v','estavel'});
writetable(tab,fullfile(raiz,'dados','equilibrios.csv'));save(fullfile(raiz,'dados','analise-modelo.mat'),'a','p');
res=struct('u0',p.u0,'z_dobra',p.zdobra,'u_dobra',p.udobra,'Az',p.Az,'Av',p.Av,'Bu',p.Bu, ...
    'PID',struct('Kp',p.Kp,'Ki',p.Ki,'Kd',p.Kd),'RL',struct('kp',p.kp,'ki',p.ki,'kd',p.kd), ...
    'polinomio_erro',[1 p.kd p.kp p.ki],'P_erro',P,'identidade_Dulac',a.dulac);
fid=fopen(fullfile(raiz,'dados','analise-modelo.json'),'w','n','UTF-8');fprintf(fid,'%s',jsonencode(res,PrettyPrint=true));fclose(fid);
disp(res);
end
