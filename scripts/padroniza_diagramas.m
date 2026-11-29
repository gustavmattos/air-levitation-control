function padroniza_diagramas
% Ajustes de exibicao dos modelos reais; nao alteram suas equacoes.
raiz=fileparts(fileparts(mfilename('fullpath')));
for n={'levitacao_aberta','levitacao_controle'}
    nome=n{1};load_system(fullfile(raiz,'modelos',[nome '.slx']));
    blocos=find_system(nome,'SearchDepth',1,'Type','Block');
    for j=1:numel(blocos),set_param(blocos{j},'ShowName','on','FontSize','12');end
    for b={'u','d','z','vel','Velocidade','Altura'}
        set_param([nome '/Planta/' b{1}],'ShowName','on','FontSize','12');
    end
    if strcmp(nome,'levitacao_controle')
        nomes={'z_r','dz_r','ddz_r','d'};ph=get_param([nome '/Separar'],'PortHandles');
        for j=1:4,set_param(get_param(ph.Outport(j),'Line'),'Name',nomes{j});end
        for q={'Limite_u','u';'Planta','z'}'
            ph=get_param([nome '/' q{1}],'PortHandles');
            set_param(get_param(ph.Outport(1),'Line'),'Name',q{2});
        end
    end
    save_system(nome);close_system(nome,0);
end
end
