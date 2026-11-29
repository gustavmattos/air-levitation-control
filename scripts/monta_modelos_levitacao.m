function monta_modelos_levitacao
raiz=fileparts(fileparts(mfilename('fullpath')));load_system('simulink');
for fechado=[false true]
    if fechado,nome='levitacao_controle';else,nome='levitacao_aberta';end
    if bdIsLoaded(nome),close_system(nome,0);end
    new_system(nome);set_param(nome,'Solver','ode45','RelTol','1e-8','AbsTol','1e-10', ...
        'MaxStep','.005','StopTime','40','SignalLogging','on','SignalLoggingName','logsout', ...
        'Location',[80 80 1300 720]);
    mw=get_param(nome,'ModelWorkspace');mw.DataSource='Model File';p=parametros_levitacao;
    vals=struct('al_pl',p.alpha,'be_pl',p.beta,'k_pl',p.k,'grav',p.g, ...
        'al_n',p.alpha,'be_n',p.beta,'k_n',p.k,'z_ini',.3,'vel_ini',0, ...
        'I_ini',0,'kp_n',p.kp,'ki_n',p.ki,'kd_n',p.kd,'Kaw',p.kaw, ...
        'Kp_pid',p.Kp,'Ki_pid',p.Ki,'Kd_pid',p.Kd,'u_bias',p.u0, ...
        'tipo',1,'u_aberta',p.u0,'d_aberta',0,'z_lim_inf',.08,'z_lim_sup',.6);
    fs=fieldnames(vals);for k=1:numel(fs),assignin(mw,fs{k},vals.(fs{k}));end
    t=(0:.005:40)';assignin(mw,'sinais',[t referencias_levitacao(t,'regulacao') zeros(size(t))]);
    if fechado
        add(nome,'simulink/Sources/From Workspace','Referencias',[25 55 140 100],'VariableName','sinais');
        add(nome,'simulink/Signal Routing/Demux','Separar',[175 40 180 155],'Outputs','4');
        add_line(nome,'Referencias/1','Separar/1');
        add(nome,'built-in/Subsystem','Controle',[325 40 490 210]);controle([nome '/Controle']);
        add(nome,'simulink/Discontinuities/Saturation','Limite_u',[560 105 605 145],'LowerLimit','0','UpperLimit','10');
        add(nome,'built-in/Subsystem','Planta',[680 95 820 175]);planta([nome '/Planta']);
        for k=1:3,add_line(nome,sprintf('Separar/%d',k),sprintf('Controle/%d',k),'autorouting','on');end
        add_line(nome,'Separar/4','Planta/2','autorouting','on');
        add_line(nome,'Controle/1','Limite_u/1');add_line(nome,'Limite_u/1','Planta/1');
        add_line(nome,'Planta/1','Controle/4','autorouting','on');
        add_line(nome,'Planta/2','Controle/5','autorouting','on');
        add_line(nome,'Limite_u/1','Controle/6','autorouting','on');
        add(nome,'simulink/Sinks/Scope','Altura',[940 60 980 105],'NumInputPorts','2');
        add_line(nome,'Separar/1','Altura/1','autorouting','on');add_line(nome,'Planta/1','Altura/2','autorouting','on');
        add(nome,'simulink/Sinks/Scope','Comando',[940 165 980 205]);
        add_line(nome,'Limite_u/1','Comando/1','autorouting','on');
        registra(nome,'Separar',1,'r');registra(nome,'Separar',2,'dr');registra(nome,'Separar',3,'ddr');registra(nome,'Separar',4,'dist');
        registra(nome,'Limite_u',1,'u');registra(nome,'Controle',1,'u_req');
        registra(nome,'Controle/Integral',1,'integral');registra(nome,'Controle/Soma_nu',1,'nu');
        registra(nome,'Controle/Inversao/Nu_admissivel',1,'nu_adm');
        registra(nome,'Controle/PI_D',1,'u_pid_raw');
    else
        add(nome,'simulink/Sources/Constant','Entrada',[40 95 95 125],'Value','u_aberta');
        add(nome,'simulink/Discontinuities/Saturation','Limite_u',[150 90 190 130],'LowerLimit','0','UpperLimit','10');
        add(nome,'simulink/Sources/Constant','Perturbacao',[155 195 195 225],'Value','d_aberta');
        add(nome,'built-in/Subsystem','Planta',[300 85 440 165]);planta([nome '/Planta']);
        add(nome,'simulink/Sinks/Scope','Estados',[580 80 620 125],'NumInputPorts','2');
        add_line(nome,'Entrada/1','Limite_u/1');add_line(nome,'Limite_u/1','Planta/1');
        add_line(nome,'Perturbacao/1','Planta/2','autorouting','on');
        add_line(nome,'Planta/1','Estados/1');add_line(nome,'Planta/2','Estados/2','autorouting','on');
        registra(nome,'Limite_u',1,'u');
    end
    registra(nome,'Planta',1,'z');registra(nome,'Planta',2,'vel');
    registra(nome,'Planta/Soma_aceleracao',1,'acc');
    add(nome,'simulink/User-Defined Functions/Fcn','Dominio',[675 280 840 315], ...
        'Expr','(u<z_lim_inf)||(u>z_lim_sup)');
    add(nome,'simulink/Sinks/Stop Simulation','Parar_fora_dominio',[930 280 970 315]);
    add_line(nome,'Planta/1','Dominio/1','autorouting','on');add_line(nome,'Dominio/1','Parar_fora_dominio/1');
    blocos=find_system(nome,'LookUnderMasks','all','Type','Block');
    for k=1:numel(blocos)
        if ~strcmp(get_param(blocos{k},'BlockType'),'SubSystem'),set_param(blocos{k},'ShowName','off');end
    end
    save_system(nome,fullfile(raiz,'modelos',[nome '.slx']));close_system(nome,0);
end
end

function planta(s)
add(s,'built-in/Inport','u',[15 70 45 90],'Port','1');add(s,'built-in/Inport','d',[15 320 45 340],'Port','2');
add(s,'simulink/Math Operations/Gain','k',[85 55 125 100],'Gain','k_pl');
add(s,'simulink/Math Operations/Product','Fluxo',[180 50 215 100],'Inputs','*/');
add(s,'simulink/Math Operations/Sum','Relativa',[260 52 285 82],'Inputs','+-','IconShape','round');
add(s,'simulink/Math Operations/Math Function','Quadrado_rel',[330 50 370 90],'Operator','square');
add(s,'simulink/Math Operations/Gain','alpha',[420 50 465 95],'Gain','al_pl');
add(s,'simulink/Math Operations/Math Function','Quadrado_u',[100 180 140 220],'Operator','square');
add(s,'simulink/Math Operations/Gain','beta',[190 178 235 223],'Gain','be_pl');
add(s,'simulink/User-Defined Functions/Fcn','Cubo_z',[180 265 235 300],'Expr','u^3');
add(s,'simulink/Math Operations/Product','Correcao',[330 180 370 225],'Inputs','*/');
add(s,'simulink/Sources/Constant','g',[420 255 465 285],'Value','grav');
add(s,'simulink/Math Operations/Sum','Soma_aceleracao',[535 110 570 175],'Inputs','+--+','IconShape','round');
add(s,'simulink/Continuous/Integrator','Velocidade',[645 115 680 150],'InitialCondition','vel_ini');
add(s,'simulink/Continuous/Integrator','Altura',[760 115 795 150],'InitialCondition','z_ini');
add(s,'built-in/Outport','z',[890 115 920 135],'Port','1');add(s,'built-in/Outport','vel',[890 205 920 225],'Port','2');
links={'u/1','k/1';'k/1','Fluxo/1';'Altura/1','Fluxo/2';'Velocidade/1','Relativa/1';'Fluxo/1','Relativa/2'; ...
 'Relativa/1','Quadrado_rel/1';'Quadrado_rel/1','alpha/1';'alpha/1','Soma_aceleracao/1'; ...
 'u/1','Quadrado_u/1';'Quadrado_u/1','beta/1';'beta/1','Correcao/1';'Altura/1','Cubo_z/1'; ...
 'Cubo_z/1','Correcao/2';'Correcao/1','Soma_aceleracao/2';'g/1','Soma_aceleracao/3';'d/1','Soma_aceleracao/4'; ...
 'Soma_aceleracao/1','Velocidade/1';'Velocidade/1','Altura/1';'Altura/1','z/1';'Velocidade/1','vel/1'};
conecta(s,links);
end

function controle(s)
for k=1:6,nomes={'r','dr','ddr','z','vel','u_real'};add(s,'built-in/Inport',nomes{k},[15 25+65*k 45 45+65*k],'Port',num2str(k));end
add(s,'simulink/Math Operations/Sum','Erro',[100 90 125 120],'Inputs','+-','IconShape','round');
add(s,'simulink/Math Operations/Sum','Erro_vel',[100 185 125 215],'Inputs','+-','IconShape','round');
add(s,'simulink/Continuous/Integrator','Integral',[310 360 345 395],'InitialCondition','I_ini');
add(s,'simulink/Math Operations/Gain','P_n',[190 90 235 125],'Gain','kp_n');
add(s,'simulink/Math Operations/Gain','D_n',[190 185 235 220],'Gain','kd_n');
add(s,'simulink/Math Operations/Gain','I_n',[400 280 440 315],'Gain','ki_n');
add(s,'simulink/Math Operations/Sum','Soma_nu',[490 120 525 185],'Inputs','++++','IconShape','round');
add(s,'built-in/Subsystem','Inversao',[600 110 740 185]);inversao([s '/Inversao']);
add(s,'simulink/Math Operations/Gain','P_pid',[190 485 230 520],'Gain','Kp_pid');
add(s,'simulink/Math Operations/Gain','I_pid',[400 420 440 455],'Gain','Ki_pid');
add(s,'simulink/Math Operations/Gain','D_pid',[190 585 230 620],'Gain','Kd_pid');
add(s,'simulink/Sources/Constant','Bias',[400 535 440 565],'Value','u_bias');
add(s,'simulink/Math Operations/Sum','PI_D',[490 480 525 545],'Inputs','++-+','IconShape','round');
add(s,'simulink/Sources/Constant','Modo',[775 300 815 330],'Value','tipo');
add(s,'simulink/Signal Routing/Switch','Escolha_u',[875 170 920 235],'Criteria','u2 >= Threshold','Threshold','.5');
add(s,'built-in/Outport','u_cmd',[990 190 1020 210],'Port','1');
add(s,'simulink/Signal Routing/Mux','Estado_acao',[100 685 105 780],'Inputs','3');
add(s,'simulink/User-Defined Functions/Fcn','Aceleracao_nominal',[170 705 330 755], ...
 'Expr','al_n*(u(2)-k_n*u(3)/u(1))^2-be_n*u(3)^2/u(1)^3-grav');
add(s,'simulink/Math Operations/Sum','Residuo_nu',[400 705 430 735],'Inputs','+-','IconShape','round');
add(s,'simulink/Math Operations/Gain','AW_n',[495 700 555 740],'Gain','Kaw/ki_n');
add(s,'simulink/Math Operations/Sum','Residuo_u',[400 820 430 850],'Inputs','+-','IconShape','round');
add(s,'simulink/Math Operations/Gain','AW_pid',[495 815 555 855],'Gain','Kaw/Ki_pid');
add(s,'simulink/Signal Routing/Switch','Escolha_AW',[620 740 665 805],'Criteria','u2 >= Threshold','Threshold','.5');
add(s,'simulink/Math Operations/Sum','Entrada_integral',[250 355 280 390],'Inputs','++','IconShape','round');
links={'r/1','Erro/1';'z/1','Erro/2';'dr/1','Erro_vel/1';'vel/1','Erro_vel/2'; ...
 'Erro/1','P_n/1';'Erro_vel/1','D_n/1';'Integral/1','I_n/1';'ddr/1','Soma_nu/1'; ...
 'P_n/1','Soma_nu/2';'D_n/1','Soma_nu/3';'I_n/1','Soma_nu/4';'Soma_nu/1','Inversao/1'; ...
 'z/1','Inversao/2';'vel/1','Inversao/3';'Inversao/1','Escolha_u/1';'Modo/1','Escolha_u/2'; ...
 'Erro/1','P_pid/1';'Integral/1','I_pid/1';'vel/1','D_pid/1';'P_pid/1','PI_D/1';'I_pid/1','PI_D/2'; ...
 'D_pid/1','PI_D/3';'Bias/1','PI_D/4';'PI_D/1','Escolha_u/3';'Escolha_u/1','u_cmd/1'; ...
 'z/1','Estado_acao/1';'vel/1','Estado_acao/2';'u_real/1','Estado_acao/3';'Estado_acao/1','Aceleracao_nominal/1'; ...
 'Aceleracao_nominal/1','Residuo_nu/1';'Soma_nu/1','Residuo_nu/2';'Residuo_nu/1','AW_n/1'; ...
 'u_real/1','Residuo_u/1';'PI_D/1','Residuo_u/2';'Residuo_u/1','AW_pid/1';'AW_n/1','Escolha_AW/1'; ...
 'Modo/1','Escolha_AW/2';'AW_pid/1','Escolha_AW/3';'Erro/1','Entrada_integral/1'; ...
 'Escolha_AW/1','Entrada_integral/2';'Entrada_integral/1','Integral/1'};
conecta(s,links);
end

function inversao(s)
add(s,'built-in/Inport','nu',[15 30 45 50],'Port','1');add(s,'built-in/Inport','z',[15 120 45 140],'Port','2');
add(s,'built-in/Inport','vel',[15 220 45 240],'Port','3');
add(s,'simulink/User-Defined Functions/Fcn','c',[95 100 205 145],'Expr','al_n*k_n^2/u^2-be_n/u^3');
add(s,'simulink/Signal Routing/Mux','Estado',[75 190 80 260],'Inputs','2');
add(s,'simulink/User-Defined Functions/Fcn','b',[110 205 220 250],'Expr','-2*al_n*k_n*u(2)/u(1)');
add(s,'simulink/User-Defined Functions/Fcn','d',[100 300 210 345],'Expr','al_n*u^2-grav');
add(s,'simulink/Signal Routing/Mux','Coeficientes',[270 100 275 350],'Inputs','3');
add(s,'simulink/User-Defined Functions/Fcn','Vertice',[320 80 430 125],'Expr','-u(2)/(2*u(1))');
add(s,'simulink/Discontinuities/Saturation','Vertice_limitado',[475 85 515 120],'LowerLimit','0','UpperLimit','10');
add(s,'simulink/Signal Routing/Mux','Para_minimo',[570 175 575 240],'Inputs','2');
add(s,'simulink/User-Defined Functions/Fcn','Minimo',[615 180 770 230],'Expr','u(1)*u(4)^2+u(2)*u(4)+u(3)');
add(s,'simulink/User-Defined Functions/Fcn','Em_dez',[320 290 430 335],'Expr','100*u(1)+10*u(2)+u(3)');
add(s,'simulink/Math Operations/MinMax','Maximo',[615 290 670 340],'Function','max','Inputs','2');
add(s,'simulink/Math Operations/MinMax','Limite_inferior_nu',[825 60 880 110],'Function','max','Inputs','2');
add(s,'simulink/Math Operations/MinMax','Nu_admissivel',[940 100 995 150],'Function','min','Inputs','2');
add(s,'simulink/Signal Routing/Mux','Para_delta',[1050 225 1055 290],'Inputs','2');
add(s,'simulink/User-Defined Functions/Fcn','Delta',[1095 230 1245 275],'Expr','u(2)^2-4*u(1)*(u(3)-u(4))');
add(s,'simulink/Discontinuities/Saturation','Delta_arredondamento',[1300 235 1340 270],'LowerLimit','0','UpperLimit','inf');
add(s,'simulink/Math Operations/Math Function','Raiz_delta',[1390 230 1435 275],'Operator','sqrt');
add(s,'simulink/Signal Routing/Mux','Para_raizes',[1490 310 1495 375],'Inputs','2');
add(s,'simulink/User-Defined Functions/Fcn','Raiz_mais',[1550 280 1700 325],'Expr','(-u(2)+u(4))/(2*u(1))');
add(s,'simulink/User-Defined Functions/Fcn','Raiz_menos',[1550 440 1700 485],'Expr','(-u(2)-u(4))/(2*u(1))');
add(s,'simulink/User-Defined Functions/Fcn','Raiz_admissivel',[1760 330 1900 375],'Expr','(u>=-1e-9)&&(u<=10+1e-9)');
add(s,'simulink/Signal Routing/Switch','Selecionar_raiz',[1960 300 2005 365],'Criteria','u2 >= Threshold','Threshold','.5');
add(s,'simulink/Discontinuities/Saturation','Ajuste_arredondamento',[2060 305 2100 340],'LowerLimit','0','UpperLimit','10');
add(s,'built-in/Outport','u',[2170 310 2200 330],'Port','1');
links={'z/1','c/1';'z/1','Estado/1';'vel/1','Estado/2';'Estado/1','b/1';'vel/1','d/1'; ...
 'c/1','Coeficientes/1';'b/1','Coeficientes/2';'d/1','Coeficientes/3';'Coeficientes/1','Vertice/1'; ...
 'Vertice/1','Vertice_limitado/1';'Coeficientes/1','Para_minimo/1';'Vertice_limitado/1','Para_minimo/2'; ...
 'Para_minimo/1','Minimo/1';'Coeficientes/1','Em_dez/1';'Em_dez/1','Maximo/1';'d/1','Maximo/2'; ...
 'nu/1','Limite_inferior_nu/1';'Minimo/1','Limite_inferior_nu/2'; ...
 'Limite_inferior_nu/1','Nu_admissivel/1';'Maximo/1','Nu_admissivel/2'; ...
 'Coeficientes/1','Para_delta/1';'Nu_admissivel/1','Para_delta/2';'Para_delta/1','Delta/1'; ...
 'Delta/1','Delta_arredondamento/1';'Delta_arredondamento/1','Raiz_delta/1'; ...
 'Coeficientes/1','Para_raizes/1';'Raiz_delta/1','Para_raizes/2';'Para_raizes/1','Raiz_mais/1'; ...
 'Para_raizes/1','Raiz_menos/1';'Raiz_mais/1','Raiz_admissivel/1';'Raiz_mais/1','Selecionar_raiz/1'; ...
 'Raiz_admissivel/1','Selecionar_raiz/2';'Raiz_menos/1','Selecionar_raiz/3'; ...
 'Selecionar_raiz/1','Ajuste_arredondamento/1';'Ajuste_arredondamento/1','u/1'};
conecta(s,links);
end
function add(s,lib,nome,pos,varargin)
add_block(lib,[s '/' nome],'Position',pos,varargin{:});
end
function conecta(s,links)
for j=1:size(links,1),add_line(s,links{j,1},links{j,2},'autorouting','on');end
end
function registra(m,b,i,nome)
ph=get_param([m '/' b],'PortHandles');set_param(ph.Outport(i),'DataLogging','on', ...
 'DataLoggingNameMode','Custom','DataLoggingName',nome);
end
