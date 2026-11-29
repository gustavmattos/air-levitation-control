<h1 align="center">Levitação por ar</h1>
<p align="center"><strong>Controle de altura de uma esfera com MATLAB e Simulink</strong></p>
<p align="center">
  <img src="https://img.shields.io/badge/UFSC-DAS5142-143d65?style=flat-square" alt="UFSC · DAS5142">
  <img src="https://img.shields.io/badge/MATLAB-R2026b-e06725?style=flat-square" alt="MATLAB R2026b">
  <img src="https://img.shields.io/badge/Simulink-32_ensaios_em_malha_fechada-19768b?style=flat-square" alt="32 ensaios em malha fechada">
</p>

<p align="center">
  <a href="#resultados">Resultados</a> ·
  <a href="#como-reproduzir">Como reproduzir</a> ·
  <a href="#estrutura-do-repositório">Arquivos</a>
</p>

**Como manter uma esfera levitada e fazê-la seguir uma trajetória quando o comando do ventilador tem limite?** Modelei a dinâmica da esfera e comparei um PID local com realimentação linearizante com ação integral (RL+I). Testei os dois controladores no Simulink com referências de altura, perturbações e variações de parâmetros.

<p align="center">
  <img src="figuras/f05-rastreio.png" alt="Gráfico de rastreio senoidal com três painéis: altura, erro e comando. A RL+I acompanha a senoide de referência enquanto o PID apresenta atraso." width="420">
</p>
<p align="center"><em>Rastreio senoidal · referência em azul, RL+I em amarelo e PID em laranja</em></p>

## Resultados

| Ensaio | PID local | RL+I |
| --- | ---: | ---: |
| Regulação · erro máximo na transição | 39,31 mm | < 0,001 mm |
| Rastreio senoidal nominal · erro RMS | 10,700 mm | < 0,001 mm |
| Rejeição de perturbações · erro RMS | 1,646 mm | 1,625 mm |
| Rastreio senoidal com variações de até ±20% em dois parâmetros · maior erro RMS | 14,090 mm | 0,469 mm |

O cálculo do erro RMS usa a janela de 10 a 40 s. No rastreio nominal, a RL+I usa o modelo da planta e as derivadas da referência para calcular o comando. Na rejeição de perturbações, os dois controladores tiveram erros próximos. Os valores muito pequenos no caso nominal refletem as condições ideais da simulação.

O ensaio que mais mostra o limite da RL+I é a transição de **0,35 m em 0,25 s**. Em parte da manobra, a aceleração pedida ficou fora do que o modelo consegue produzir com o comando permitido. A altura ultrapassou o limite de teste de 0,60 m, e a simulação foi interrompida em cerca de 5,27 s. A faixa de altura foi definida para o ensaio numérico.

[Ver dados dos ensaios](dados/metricas.csv) · [Ver gráfico do caso extremo](figuras/f08-limite-factibilidade.png)

## Modelo em malha fechada

<img src="figuras/f02-controle-simulink.png" alt="Diagrama do Simulink com entradas de referência e perturbação, bloco de controle, saturação do comando, planta, realimentação dos estados, Scopes e bloco de parada." width="950">

Usei a altura `z` e a velocidade vertical `dz/dt` como estados, com comando `0 ≤ u ≤ 10`. A inversão da planta gera uma equação quadrática em `u`. Antes de escolher a raiz, o controlador limita a aceleração pedida ao intervalo que a planta consegue produzir naquele estado. O anti-windup corrige a ação integral quando a aceleração disponível difere da solicitada.

Em malha aberta, o modelo tem uma bifurcação sela-nó em `z = 0,05 m` e `u ≈ 0,667`. Acima desse comando, o ramo superior é localmente estável e o inferior é instável. Usei o critério de Dulac para excluir ciclos autônomos com comando constante positivo.

[Planta em blocos](figuras/f01-planta-simulink.png) · [Diagrama de bifurcação](figuras/f03a-bifurcacao.png) · [Retrato de fase](figuras/f03b-fase-aberta.png) · [Rejeição de perturbações](figuras/f06-perturbacao.png)

## Como reproduzir

Clone o repositório e abra a pasta no **MATLAB R2026b com Simulink**, versão usada no trabalho.

### Gerar as figuras a partir dos dados salvos

```matlab
addpath('scripts')
gera_figuras
```

O script exporta para `figuras/` os diagramas dos modelos `.slx` e os gráficos dos resultados salvos em `dados/`. As versões editáveis dos gráficos ficam em `dados/figuras-editaveis/`.

### Construir os modelos e executar os ensaios

```matlab
addpath('scripts')
executa_tudo
```

O script monta os modelos, executa os ensaios abertos, exporta as séries em CSV e gera as figuras. Ele reaproveita os ensaios de malha fechada do checkpoint `dados/simulacoes-fechadas.mat`. Para rodar os 32 novamente, mova esse arquivo para fora da pasta `dados/` antes de executar o comando.

### Conferir as trajetórias em Python

Depois de executar `executa_tudo`, rode os comandos abaixo. A conferência integra as equações diretamente com SciPy e compara dez trajetórias com os CSVs exportados pelo Simulink.

```bash
python -m pip install numpy scipy
python scripts/valida_resultados.py
```

Na conferência do trabalho, a maior diferença de altura entre as implementações foi de **0,011 mm**. [Ver os resultados da conferência](dados/validacao-independente.json).

## Estrutura do repositório

| Pasta | Conteúdo |
| --- | --- |
| [`scripts/`](scripts/) | Parâmetros, análise, construção dos modelos, simulações, exportação dos gráficos e conferência em Python |
| [`modelos/`](modelos/) | Modelos executáveis em malha aberta e fechada no Simulink |
| [`figuras/`](figuras/) | Diagramas, retrato de fase e gráficos de resposta |
| [`dados/`](dados/) | Resultados MATLAB das simulações, métricas e registros de validação |

---

**Gustavo Mafra Terra Mattos** · [@gustavmattos](https://github.com/gustavmattos)

Trabalho final individual de **DAS5142 — Sistemas Dinâmicos** · Engenharia de Controle e Automação, UFSC.
