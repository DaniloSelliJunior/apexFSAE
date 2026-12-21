# 1. Visão geral

## O que é

O ApexFSAE simula, em tempo real, um carro de Fórmula SAE fazendo curvas: as forças em cada pneu, a transferência
de carga, a geometria da direção e o torque que o piloto sente no volante. Ele responde à pergunta **"se eu mudar
esta geometria, o que acontece com o comportamento do carro e com a direção?"** antes de alguém fabricar uma peça.

O programa é desktop (Windows e Linux), feito com a física em Rust e a interface em React, empacotado com Tauri.

## Para que serve na equipe

- **Decidir geometria antes da manufatura.** Ackermann, steering ratio, curso do volante, caster, KPI, scrub,
  entre-eixos, bitolas, CG e distribuição de transferência de carga viram uma comparação objetiva entre dois
  setups, em segundos.
- **Projetar o peso da direção.** O torque no volante aparece separado por origem: pneu, geometria (KPI + caster) e
  atrito da cremalheira. Isso ajuda a escolher a geometria pensando no piloto, principalmente em grampo.
- **Preparar a asa.** Com a aerodinâmica opcional dá para estimar o ganho de aderência e o efeito do centro de
  pressão no equilíbrio antes de o pacote existir.
- **Comparar sem a variação do piloto.** O piloto automático e as manobras padronizadas repetem exatamente a mesma
  linha e velocidade para dois setups.

**O que ele ainda não é:** uma previsão absoluta do carro real. Os resultados são confiáveis para **comparar**
setups e ver **tendências**. Os valores absolutos dependem de calibrar o pneu e de correlacionar com a telemetria
do carro (ver [Limitações e roadmap](07-limitacoes-e-roadmap.md)).

## As telas

### Painel de setup (esquerda)

- **Direção:** curso do volante, steering ratio, Ackermann, caster, offset do cubo, scrub radius, KPI e atrito da
  cremalheira. Mostra também o trail mecânico resultante.
- **Suspensão:** TLLTD (distribuição da transferência de carga lateral).
- **Massa e geometria:** massa com piloto, peso na frente, altura do CG, entre-eixos, bitolas e inércia em guinada.
- **Aerodinâmica:** liga/desliga da asa; com ela ligada aparecem CL·A, centro de pressão e CdA com asa.
- **Avançado** (recolhido): pneu (Magic Formula), trem de força e resistências, geometria das provas.
- **Ajustes do simulador** (recolhido): controle de tração, ganho do controle de velocidade, velocidade máxima
  do volante e atraso da transferência de carga. **Não são números do carro**, são do modelo.

Cada campo tem slider e caixa numérica para digitar o valor exato. Valores fisicamente impossíveis são recusados e
o erro aparece no topo do painel. A descrição de cada parâmetro está em [Parâmetros](03-parametros.md).

**Salvar / Carregar / Padrão:**
- *Salvar* grava `apexfsae_setup_<nome>.json` na pasta Downloads (carro + geometria das provas).
- *Carregar* lista os setups dessa pasta. Para usar o setup de outra pessoa, copie o `.json` para lá.
- *Padrão* volta todos os valores aos de fábrica.
- O app **guarda o setup em uso** e o restaura ao abrir.

### Pista (centro)

- **Provas:** Skidpad, Slalom (espaçamento 9, 10 ou 12 m) e Livre.
- **Piloto automático** (ligado por padrão no Skidpad e no Slalom): segue a linha tracejada da prova. No modo
  Livre, ou com o piloto desligado, dirige-se arrastando o mouse na pista, com A/D ou as setas (Shift = ajuste fino,
  Espaço = centraliza, roda do mouse = zoom).
- **Velocidade-alvo:** o controle de velocidade tenta manter esse valor.
- **Iniciar / Resetar:** a simulação começa pausada; Resetar volta o carro à largada.
- **Exportar CSV:** grava a corrida (100 Hz, até 10 min) em Downloads.
- No carro, cada pneu tem um vetor de força colorido de verde (folga) a vermelho (no limite ou além).

### Telemetria (direita)

Velocidade, aceleração lateral, torque no volante, deriva do corpo, taxa de guinada, torque geométrico
(KPI + caster), downforce e erro lateral do piloto. Abaixo, gráficos dos últimos 10 s (torque, ay, guinada,
deriva por eixo) e o gráfico **Fy × α**: a curva de cada pneu na carga atual, com o ponto onde ele está trabalhando.

### Análise A × B (aba no topo)

Roda manobras padronizadas em dois setups e compara:

- **A (referência):** o setup atual fixado, ou um setup salvo.
- **B (atual):** o que está no painel.

A tabela mostra as 6 métricas principais e B − A ("Ver todas" abre as 26). Os gráficos sobrepõem as curvas (A
tracejado). Cada métrica está explicada em [Piloto automático e análise](04-piloto-e-analise.md).

### Tema

Seletor no cabeçalho: Sistema, Escuro ou Claro. A identidade visual é a mesma do Route-Telemetry-Converter.

## Instalar

- **Windows:** baixe `ApexFSAE_<versão>_x64-setup.exe` em
  [Releases](https://github.com/DaniloSelliJunior/apexfsae/releases/latest). Se o Windows avisar "O Windows
  protegeu o computador", clique em *Mais informações* → *Executar assim mesmo* (o instalador não tem assinatura
  digital paga).
- **Fedora:** `sudo dnf install ./ApexFSAE-<versão>-1.x86_64.rpm`
- **Ubuntu/Debian:** `sudo apt install ./ApexFSAE_<versão>_amd64.deb`
- **Qualquer Linux:** `chmod +x ApexFSAE_<versão>_amd64.AppImage` e execute.

Para compilar a partir do código, ver o [README](../README.md#desenvolvimento).
