function executa_tudo
% Executar no MATLAB com addpath('scripts'); executa_tudo.
% Ensaios fechados existentes sao retomados pelo checkpoint de parametros.
monta_modelos_levitacao;
executa_ensaios;
padroniza_diagramas;
gera_figuras;
end
