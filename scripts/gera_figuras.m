function gera_figuras
raiz=fileparts(fileparts(mfilename('fullpath')));a=analisa_modelo;p=a.parametros;
D=load(fullfile(raiz,'dados','simulacoes-fechadas.mat'));O=load(fullfile(raiz,'dados','simulacoes-abertas.mat'));
figs=fullfile(raiz,'figuras');ed=fullfile(raiz,'dados','figuras-editaveis');if ~exist(ed,'dir'),mkdir(ed);end
azul=[0 .447 .741];amarelo=[1 1 0];laranja=[.85 .325 .098];
% Capturas reais do Simulink: nenhuma reconstrucao grafica dos blocos.
for nome={'levitacao_aberta','levitacao_controle'}
    load_system(fullfile(raiz,'modelos',[nome{1} '.slx']));
end
print('-slevitacao_aberta/Planta','-dpng','-r250',fullfile(figs,'f01-planta-simulink.png'));
print('-slevitacao_controle','-dpng','-r250',fullfile(figs,'f02-controle-simulink.png'));
print('-slevitacao_controle/Controle','-dpng','-r200',fullfile(figs,'complemento-controladores-internos.png'));
print('-slevitacao_controle/Controle/Inversao','-dpng','-r200',fullfile(figs,'complemento-inversao-quadratica.png'));
close_system('levitacao_aberta',0);close_system('levitacao_controle',0);

f=figura(8.6,6.5);ax=axes(f);hold(ax,'on');
ms=a.estavel;plot(ax,a.u(ms),a.z(ms),'Color',[0 .3 .75],'LineWidth',1.1);
plot(ax,a.u(~ms),a.z(~ms),'--','Color',[.8 .1 .1],'LineWidth',1.1);
plot(ax,p.udobra,p.zdobra,'ko','MarkerFaceColor','k','MarkerSize',4);
plot(ax,p.u0,p.z0,'o','MarkerFaceColor',[0 .3 .75],'MarkerEdgeColor','k','MarkerSize',4);
classico(ax);xlim(ax,[0 10]);ylim(ax,[0 1.35]);xlabel(ax,'u_0');ylabel(ax,'z_{eq} (m)');
lg=legend(ax,{'estável','instável','dobra','operação nominal'},'Location','northwest','FontSize',7);lg.AutoUpdate='off';
salva(f,'f03a-bifurcacao');

f=figura(8.6,6.5);ax=axes(f);hold(ax,'on');
[Z,V]=meshgrid(linspace(.08,.6,19),linspace(-.6,1.25,19));
F1=V;F2=p.alpha*(V-p.k*p.u0./Z).^2-p.beta*p.u0^2./Z.^3-p.g;
norma=sqrt((F1/.027).^2+(F2/.103).^2);quiver(ax,Z,V,.65*F1./norma,.65*F2./norma,0,'Color',[.7 .7 .7],'LineWidth',.4,'HandleVisibility','off');
for j=1:4,d=O.abertas{j};plot(ax,d.z,d.vel,'b-','LineWidth',.9,'HandleVisibility','off');end
plot(ax,.3,0,'o','MarkerFaceColor',[0 .3 .75],'MarkerEdgeColor','k','MarkerSize',5);
classico(ax);xlim(ax,[.08 .6]);ylim(ax,[-.6 1.25]);xlabel(ax,'z (m)');ylabel(ax,'dz/dt (m/s)');
salva(f,'f03b-fase-aberta');

% Respostas temporais no padrao visual do Scope adotado nos labs.
for caso={'regulacao','seno'}
    q=busca(caso{1},'RL');b=busca(caso{1},'PID');
    f=figura(8.6,10.7);tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
    ax=nexttile;scope(ax);h1=plot(ax,q.t,q.r,'Color',azul,'LineWidth',.9);h2=plot(ax,q.t,q.z,'Color',amarelo,'LineWidth',.85);h3=plot(ax,b.t,b.z,'Color',laranja,'LineWidth',.9);
    ylabel(ax,'z (m)');legscope(ax,[h1 h2 h3],{'z_r','RL+I','PID'});
    ax=nexttile;scope(ax);plot(ax,q.t,1e3*(q.r-q.z),'Color',amarelo,'LineWidth',.85);plot(ax,b.t,1e3*(b.r-b.z),'Color',laranja,'LineWidth',.9);ylabel(ax,'e (mm)');
    ax=nexttile;scope(ax);plot(ax,q.t,q.u,'Color',amarelo,'LineWidth',.85);plot(ax,b.t,b.u,'Color',laranja,'LineWidth',.9);ylabel(ax,'u');xlabel(ax,'Tempo (s)');
    axes_all=findall(f,'Type','axes');for ax=axes_all(:)'
        if strcmp(caso{1},'regulacao'),xlim(ax,[4 12]);else,xlim(ax,[5 25]);end
    end
    if strcmp(caso{1},'regulacao'),nome='f04-regulacao';else,nome='f05-rastreio';end
    salva(f,nome);
end
q=busca('perturbacao','RL');b=busca('perturbacao','PID');
f=figura(8.6,10.7);tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
ax=nexttile;scope(ax);plot(ax,q.t,q.dist,'Color',amarelo,'LineWidth',.8);ylabel(ax,'d (m/s^2)');
ax=nexttile;scope(ax);h1=plot(ax,q.t,1e3*(q.r-q.z),'Color',amarelo,'LineWidth',.85);h2=plot(ax,b.t,1e3*(b.r-b.z),'Color',laranja,'LineWidth',.9);ylabel(ax,'e (mm)');legscope(ax,[h1 h2],{'RL+I','PID'});
ax=nexttile;scope(ax);plot(ax,q.t,q.u,'Color',amarelo,'LineWidth',.85);plot(ax,b.t,b.u,'Color',laranja,'LineWidth',.9);ylabel(ax,'u');xlabel(ax,'Tempo (s)');
for ax=findall(f,'Type','axes')',xlim(ax,[10 32]);end
salva(f,'f06-perturbacao');

f=figura(8.6,8.4);tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
nomes={'ci_baixa','ci_alta','ci_velocidade'};
for j=1:2
    ax=nexttile;scope(ax);hh=gobjects(3,1);cor=[amarelo;laranja;azul];
    for k=1:3
        d=busca(nomes{k},'RL');if j==1,val=d.z;else,val=d.u;end
        hh(k)=plot(ax,d.t,val,'Color',cor(k,:),'LineWidth',.85);
    end
    xlim(ax,[0 4]);if j==1,ylabel(ax,'z (m)');legscope(ax,hh,{'(0,15; 0)','(0,45; 0)','(0,30; 0,05)'});else,ylabel(ax,'u');xlabel(ax,'Tempo (s)');end
end
salva(f,'f07-condicoes-iniciais');

q=busca('limites','RL');b=busca('limites','PID');
f=figura(8.6,8.4);tiledlayout(2,1,'Padding','compact','TileSpacing','compact');
ax=nexttile;scope(ax);h1=plot(ax,b.t,b.r,'Color',azul,'LineWidth',.8);h2=plot(ax,q.t,q.z,'Color',amarelo,'LineWidth',.85);h3=plot(ax,b.t,b.z,'Color',laranja,'LineWidth',.9);
yline(ax,.6,':','Color',[.9 .3 .3],'HandleVisibility','off');xline(ax,q.t(end),':','Color',[.7 .7 .7],'HandleVisibility','off');
ylabel(ax,'z (m)');legscope(ax,[h1 h2 h3],{'z_r','RL+I','PID'});
ax=nexttile;scope(ax);plot(ax,q.t,q.u,'Color',amarelo,'LineWidth',.85);plot(ax,b.t,b.u,'Color',laranja,'LineWidth',.9);ylabel(ax,'u');xlabel(ax,'Tempo (s)');
for ax=findall(f,'Type','axes')',xlim(ax,[4.8 7]);end
salva(f,'f08-limite-factibilidade');

% Complementos ficam locais e nao aumentam o limite de seis paginas.
f=figura(8.6,6.5);ax=axes(f);scope(ax);
for j=1:5,d=O.abertas{j};plot(ax,d.t,d.z,'LineWidth',.85,'DisplayName',sprintf('u=%.3f, z_0=%.2f',d.u0,d.z0));end
xlim(ax,[0 3]);xlabel(ax,'Tempo (s)');ylabel(ax,'z (m)');
salva(f,'complemento-malha-aberta-tempo');
fprintf('FIGURAS_CONCLUIDAS\n');

    function q=busca(nome,ctrl)
        q=D.todos(strcmp({D.todos.nome},nome) & strcmp({D.todos.ctrl},ctrl));assert(isscalar(q));
    end
    function salva(f,nome)
        savefig(f,fullfile(ed,[nome '.fig']));
        exportgraphics(f,fullfile(figs,[nome '.png']),'Resolution',350,'Padding',6,'BackgroundColor','white');
        close(f);fprintf('FIGURA: %s\n',nome);
    end
end
function f=figura(w,h)
f=figure('Visible','off','Color','w','Units','centimeters','Position',[2 2 w h]);
set(f,'DefaultAxesFontName','Helvetica','DefaultAxesFontSize',8,'DefaultTextInterpreter','tex','DefaultLegendInterpreter','tex');
end
function scope(ax)
set(ax,'Color','k','XColor',[.35 .35 .35],'YColor',[.35 .35 .35], ...
 'GridColor',[.5 .5 .5],'GridAlpha',.6,'Box','on','NextPlot','add','FontSize',8,'FontName','Helvetica');grid(ax,'on');
end
function classico(ax)
set(ax,'Color','w','XColor',[.2 .2 .2],'YColor',[.2 .2 .2],'FontSize',8,'FontName','Helvetica','Box','on');grid(ax,'on');
end
function legscope(ax,hh,nomes)
lg=legend(ax,hh,nomes,'TextColor',[.9 .9 .9],'Color','k','EdgeColor',[.4 .4 .4], ...
    'Location','best','FontSize',7);lg.AutoUpdate='off';
end
