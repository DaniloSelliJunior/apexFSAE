# Changelog

Todas as mudanças visíveis do ApexFSAE, por versão. Formato baseado em
[Keep a Changelog](https://keepachangelog.com/pt-BR/1.1.0/); numeração semântica (ver [Releases](docs/releases.md)).

Tipos: **Adicionado**, **Alterado**, **Corrigido**, **Removido**.

## [Não lançado]

### Adicionado
- Documentação completa em `docs/`: visão geral, modelo físico, parâmetros, piloto e análise, validação,
  arquitetura, limitações e roadmap, processo de releases.
- Este CHANGELOG.
- PDF técnico para a equipe (`docs/pdf/`), com fontes LaTeX e o exemplo `dados_pdf` para regenerá-lo a cada versão.

### Alterado
- README enxugado, apontando para `docs/`.

## [0.2.0] — 2026-12-20

### Alterado
- **Piloto automático ligado por padrão** no Skidpad e no Slalom. O botão deixou de se chamar "Piloto IA".
- **Controle de tração desligado por padrão** (continua disponível em *Ajustes do simulador*).
- Painel de setup em níveis: Direção, Suspensão, Massa e geometria e Aerodinâmica visíveis; *Avançado* (pneu,
  trem de força, provas) e *Ajustes do simulador* recolhidos. Campos da asa só aparecem com a asa ligada.
- Análise A × B mostra as 6 métricas principais, com "Ver todas".

### Adicionado
- O setup em uso é guardado e restaurado ao abrir o app.

## [0.1.0] — 2026-12-16 (não publicada)

Primeira versão completa. Chegou a ser gerada como rascunho, mas não foi publicada; a 0.2.0 a substituiu.

### Adicionado
- **Física (Rust):** modelo plano de 3 graus de liberdade, RK4 a 1000 Hz; transferência de carga longitudinal e
  lateral com TLLTD; pneu Magic Formula com sensibilidade à carga e elipse de atrito; trail pneumático.
- **Direção:** Ackermann percentual, steering ratio, curso do volante; torque no volante por trabalho virtual com
  trail mecânico (caster + offset do cubo), scrub, KPI, caster com cargas verticais e atrito da cremalheira.
- **Aerodinâmica opcional:** CL·A, centro de pressão, CdA com asa.
- **Controle de velocidade** com limite de potência, tração traseira com diferencial aberto, freio com balanço e
  controle de tração opcional.
- **Piloto automático** Pure Pursuit no Skidpad e no Slalom, com erro lateral.
- **Interface:** pista com vetores de força coloridos por saturação, telemetria ao vivo, gráfico Fy × α, exportação
  CSV, painel com todos os parâmetros editáveis (slider e valor exato), salvar/carregar setup em arquivo.
- **Análise A × B:** rampa de esterço (ISO 4138) em duas velocidades, degrau de esterço (ISO 7401) e varredura em
  baixa velocidade.
- Identidade visual da Fórmula Route (mesma do Route-Telemetry-Converter), temas claro e escuro, logo.
- Instaladores para Windows e Linux e testes automáticos pelo GitHub Actions.

[Não lançado]: https://github.com/DaniloSelliJunior/apexfsae/compare/v0.2.0...HEAD
[0.2.0]: https://github.com/DaniloSelliJunior/apexfsae/releases/tag/v0.2.0
[0.1.0]: https://github.com/DaniloSelliJunior/apexfsae/commits/f23fa68
