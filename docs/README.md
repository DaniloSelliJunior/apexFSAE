# Documentação do ApexFSAE

Simulador de direção e dinâmica lateral para os protótipos da **Fórmula Route UFSCar**.

**Versão atual:** v0.2.0 (20/12/2026) — ver o [estado da release](releases.md#estado-da-versão-atual).

| Documento | O que tem |
|---|---|
| [1. Visão geral](01-visao-geral.md) | O que o programa faz, para que serve na equipe e como usar cada tela |
| [2. Modelo físico](02-modelo-fisico.md) | Todas as equações: veículo, pneu, transferência de carga, direção, aerodinâmica, controle de velocidade |
| [3. Parâmetros](03-parametros.md) | Cada parâmetro de entrada: unidade, valor padrão, faixa aceita, significado e quem da equipe fornece |
| [4. Piloto automático e análise](04-piloto-e-analise.md) | Como o piloto segue a linha e como cada métrica da análise A × B é calculada |
| [5. Validação](05-validacao.md) | O que foi verificado contra a teoria, com os números, e o que ainda não foi |
| [6. Arquitetura do código](06-arquitetura.md) | Onde fica cada coisa, comandos entre interface e física, formatos de arquivo (setup e CSV) |
| [7. Limitações e roadmap](07-limitacoes-e-roadmap.md) | O que o modelo não representa e o plano das próximas versões |
| [Releases](releases.md) | Estado da versão atual, como gerar e publicar uma nova versão |
| [CHANGELOG](../CHANGELOG.md) | O que mudou em cada versão |
| [PDF técnico](pdf/ApexFSAE-documentacao-tecnica-v0.2.0.pdf) | Documento completo para a equipe (19 páginas), com exemplos numéricos; [como gerar de novo](pdf/README.md) |

## Como manter esta documentação

A documentação acompanha o código: **toda mudança que altera física, parâmetros ou telas atualiza o documento
correspondente no mesmo commit.** Na prática:

1. Mudou uma equação → [02-modelo-fisico.md](02-modelo-fisico.md) e, se houver teste novo, [05-validacao.md](05-validacao.md).
2. Criou, removeu ou mudou o padrão de um parâmetro → [03-parametros.md](03-parametros.md).
3. Qualquer mudança visível ao usuário → uma linha em **[Não lançado]** no [CHANGELOG](../CHANGELOG.md).
4. Ao lançar uma versão → mover o bloco **[Não lançado]** para a versão nova, atualizar o
   [estado da release](releases.md#estado-da-versão-atual) e gerar o [PDF técnico](pdf/README.md) da versão.
5. Um item do roadmap foi feito ou mudou de prioridade → [07-limitacoes-e-roadmap.md](07-limitacoes-e-roadmap.md).

Os números citados (resultados de testes, valores padrão) devem bater com o código. Para conferir:
`cd src-tauri && cargo test --release --no-default-features -- --nocapture` e
`cargo run --release --no-default-features --example analise`.
