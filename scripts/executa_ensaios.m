function executa_ensaios
raiz=fileparts(fileparts(mfilename('fullpath')));p=parametros_levitacao;
nomes={'regulacao','seno','perturbacao','ci_baixa','ci_alta','ci_velocidade','limites'};
fatores=[.8 1 1.2];for a=fatores,for b=fatores,nomes{end+1}=sprintf('rob_%.1f_%.1f',a,b);end,end
load_system(fullfile(raiz,'modelos','levitacao_controle.slx'));todos=[];tab=table;
limpeza=onCleanup(@encerra); %#ok<NASGU>
checkpoint=fullfile(raiz,'dados','simulacoes-fechadas.mat');
if exist(checkpoint,'file')
    anterior=load(checkpoint,'todos','tab','p');
    assert(isequal(anterior.p,p),'Os parametros mudaram: preserve o checkpoint antes de refazer os ensaios.');
    todos=anterior.todos;tab=anterior.tab;
end
for j=1:numel(nomes)
    nome=nomes{j};[pp,tipo,z0,v0]=cenario(nome,p);
    for modo=0:1
        controlador={'PID','RL'};ctrl=controlador{modo+1};
        if ~isempty(todos)
            salvo=find(strcmp({todos.nome},nome) & strcmp({todos.ctrl},ctrl),1);
            if ~isempty(salvo)
                arquivo=fullfile(raiz,'dados',sprintf('sim_%s_%s.csv',nome,ctrl));
                if ~isfile(arquivo),exporta_csv(todos(salvo),arquivo);end
                fprintf('CHECKPOINT: %s %s ja concluido.\n',nome,ctrl);continue;
            end
        end
        t=(0:.005:40)';r=referencias_levitacao(t,tipo);d=zeros(size(t));
        if strcmp(nome,'perturbacao'),d=.05*p.g*(t>=12)-.075*p.g*(t>=24 & t<26);end
        I0=0;
        if modo==0 && any(strcmp(nome,{'regulacao','limites'}))
            ue=sqrt(p.g/(p.alpha*p.k^2/z0^2-p.beta/z0^3));I0=(ue-p.u0-p.Kp*(r(1,1)-z0)+p.Kd*v0)/p.Ki;
        end
        atualiza('levitacao_controle',pp,p,z0,v0,I0,modo,[t r d]);
        if strcmp(nome,'limites'),zc='DisableAll';else,zc='UseLocalSettings';end
        out=sim('levitacao_controle','StopTime','40','MaxStep','.005','ZeroCrossControl',zc,'ReturnWorkspaceOutputs','on');
        q=extrai(out,{'z','vel','u','r','dr','ddr','dist','integral','nu','nu_adm','u_pid_raw'},.005);
        q.nome=nome;q.ctrl=ctrl;q.k=pp.k;q.rhob=pp.rhob;q.I0=I0;q.z0=z0;q.v0=v0;
        q.finalizou=q.t(end)>39.99;
        if ~strcmp(nome,'limites'),assert(q.finalizou,'Ensaio nominal/robusto saiu do dominio: %s %s',nome,ctrl);end
        assert(min(q.u)>-1e-8 && max(q.u)<10+1e-8);
        row=metricas(q);tab=[tab;row]; %#ok<AGROW>
        if isempty(todos),todos=q;else,todos(end+1)=q;end %#ok<AGROW>
        arquivo=fullfile(raiz,'dados',sprintf('sim_%s_%s.csv',nome,ctrl));
        exporta_csv(q,arquivo);
        fprintf('SIMULINK %s %s: tf=%.5f, RMS=%.5g m, u=[%.4f %.4f], z=[%.4f %.4f]\n', ...
            nome,ctrl,q.t(end),row.rms_m,min(q.u),max(q.u),min(q.z),max(q.z));
        save(fullfile(raiz,'dados','simulacoes-fechadas.mat'),'todos','tab','p');
        writetable(tab,fullfile(raiz,'dados','metricas.csv'));
    end
end
% Conferencia de convergencia do integrador, mantendo as mesmas entradas.
base=todos(strcmp({todos.nome},'seno') & strcmp({todos.ctrl},'RL'));
t=(0:.005:40)';atualiza('levitacao_controle',p,p,.3,0,0,1,[t referencias_levitacao(t,'seno') zeros(size(t))]);
out=sim('levitacao_controle','StopTime','40','MaxStep','.001','RelTol','1e-10','AbsTol','1e-12','ReturnWorkspaceOutputs','on');
refinado=extrai(out,{'z','vel','u'},.005);erro_passo=max(abs(interp1(refinado.t,refinado.z,base.t)-base.z));
assert(erro_passo<2e-6,'Resposta depende excessivamente do passo de integracao.');
fprintf('CONVERGENCIA: max |z_h-z_h/5| = %.6g m\n',erro_passo);
save(fullfile(raiz,'dados','convergencia-passo.mat'),'erro_passo','refinado');
% Configuracao que ficara disponivel para o usuario abrir e reproduzir.
t=(0:.005:40)';atualiza('levitacao_controle',p,p,.25,0,0,1,[t referencias_levitacao(t,'regulacao') zeros(size(t))]);
save_system('levitacao_controle');close_system('levitacao_controle',0);

% Malha aberta: quatro CIs no mesmo u0 e uma entrada abaixo da dobra.
load_system(fullfile(raiz,'modelos','levitacao_aberta.slx'));
ci=[.15 0;.45 0;.3 .05;.3 -.05;.15 0];abertas=cell(5,1);
for j=1:5
    mw=get_param('levitacao_aberta','ModelWorkspace');
    assignin(mw,'z_ini',ci(j,1));assignin(mw,'vel_ini',ci(j,2));
    assignin(mw,'z_lim_inf',.026);assignin(mw,'z_lim_sup',.7);
    if j<5,entrada=p.u0;else,entrada=.5;end
    assignin(mw,'u_aberta',entrada);
    out=sim('levitacao_aberta','StopTime','8','MaxStep','.001','ReturnWorkspaceOutputs','on');
    d=extrai(out,{'z','vel','u','acc'},.001);d.z0=ci(j,1);d.v0=ci(j,2);d.u0=entrada;abertas{j}=d;
    fprintf('ABERTA CI=[%.3f %.3f], u=%.4f, tf=%.5f, zfinal=%.6f\n',ci(j,:),entrada,d.t(end),d.z(end));
end
save(fullfile(raiz,'dados','simulacoes-abertas.mat'),'abertas','p');
mw=get_param('levitacao_aberta','ModelWorkspace');assignin(mw,'z_ini',.15);assignin(mw,'vel_ini',0);assignin(mw,'u_aberta',p.u0);
save_system('levitacao_aberta');close_system('levitacao_aberta',0);
fprintf('ENSAIOS_CONCLUIDOS\n');
end

function exporta_csv(q,arquivo)
writetable(table(q.t,q.z,q.vel,q.u,q.r,q.dr,q.ddr,q.dist,q.integral, ...
    'VariableNames',{'t','z','vel','u','r','dr','ddr','dist','integral'}),arquivo);
end

function [pp,tipo,z,v]=cenario(nome,p)
pp=p;tipo=nome;z=.3;v=0;
if strcmp(nome,'regulacao'),z=.25;end
if strcmp(nome,'limites'),z=.15;end
if strcmp(nome,'ci_baixa'),z=.15;tipo='constante';end
if strcmp(nome,'ci_alta'),z=.45;tipo='constante';end
if strcmp(nome,'ci_velocidade'),v=.05;tipo='constante';end
if startsWith(nome,'rob_')
    a=split(nome,'_');pp.k=p.k*str2double(a{2});pp.rhob=p.rhob*str2double(a{3});tipo='seno';
    pp.alpha=3*pp.rhoa/(4*pp.a*pp.rhob);pp.beta=pp.rhoa*pp.k^2/pp.rhob;
end
end
function atualiza(nome,pp,p,z,v,I,modo,sinais)
mw=get_param(nome,'ModelWorkspace');
valores=struct('al_pl',pp.alpha,'be_pl',pp.beta,'k_pl',pp.k,'grav',pp.g, ...
    'z_ini',z,'vel_ini',v,'I_ini',I,'tipo',modo,'sinais',sinais);
fs=fieldnames(valores);for k=1:numel(fs),assignin(mw,fs{k},valores.(fs{k}));end
assert(p.kp==75 && p.ki==125 && p.kd==15);
end
function q=extrai(out,nomes,dt)
tf=out.tout(end);t=(0:dt:tf)';if tf-t(end)>1e-9,t=[t;tf];end
q=struct('t',t);logs=out.get('logsout');
for k=1:numel(nomes)
    x=logs.getElement(nomes{k}).Values;[tt,idx]=unique(x.Time,'last');xx=squeeze(x.Data);xx=xx(idx);
    if numel(tt)==1,y=repmat(xx,numel(t),1);else,y=interp1(tt,xx,t,'linear');end
    assert(all(isfinite(y)),['Dados nao finitos em ' nomes{k}]);q.(nomes{k})=y;
end
end
function row=metricas(q)
e=q.r-q.z;use=q.t>=10;if any(use),rms=sqrt(mean(e(use).^2));else,rms=NaN;end
assent=NaN;overs=NaN;
if strcmp(q.nome,'regulacao')
    m=q.t>=7;er=abs(q.z(m)-.35);tt=q.t(m);kk=find(er>.005,1,'last');
    if isempty(kk),assent=0;elseif kk<numel(tt),assent=tt(kk+1)-7;end
    overs=max(0,100*(max(q.z(m))-.35)/.1);
end
if strcmp(q.ctrl,'RL'),lim=abs(q.nu-q.nu_adm)>1e-7;else,lim=abs(q.u-q.u_pid_raw)>1e-7;end
sat=(q.u<=1e-7 | q.u>=10-1e-7);
row=table(string(q.nome),string(q.ctrl),q.k/.22,q.rhob/10.4,q.t(end),rms,max(abs(e)),e(end), ...
    min(q.z),max(q.z),min(q.u),max(q.u),trapz(q.t,q.u.^2),trapz(q.t,double(sat)),trapz(q.t,double(lim)),assent,overs, ...
 'VariableNames',{'caso','controlador','fator_k','fator_rhob','tf_s','rms_m','erro_max_m','erro_final_m', ...
 'z_min_m','z_max_m','u_min','u_max','esforco_u2s','saturacao_s','inviabilidade_s','acomodacao_s','sobressinal_pct'});
end
function encerra
for n={'levitacao_aberta','levitacao_controle'}
    if bdIsLoaded(n{1}),close_system(n{1},0);end
end
end
