# 5. Validação

**Resumo:** as equações foram verificadas contra a teoria clássica e contra contas manuais. O que **não** foi
validado é a correspondência com o carro real: isso exige pneu calibrado e correlação com a telemetria.

Números da v0.2.0, com os parâmetros padrão. Para reproduzir:

```bash
cd src-tauri
cargo test --release --no-default-features -- --nocapture
```

São **70 testes automáticos** (58 de unidade, 6 de validação em `tests/validation.rs` e 6 do piloto em
`tests/pilot.rs`). Eles rodam a cada push no GitHub (workflow *Testes*).

## 5.1 Contra a teoria

| Verificação | Referência independente | Resultado |
|---|---|---|
| Guinada em regime, curva suave (36 e 45 km/h) | Modelo de bicicleta linear com o mesmo Cα e o momento auto-alinhante | Erro de 0,02% e 0,07%. Sem o Mz, o modelo clássico difere 1,9% e 2,9%, exatamente o efeito do Mz |
| Ângulos de deriva em regime | Modelo de bicicleta | α dianteiro 22,80° (teoria) × 22,76° (simulação); α traseiro 3,82° × 3,83° |
| Resposta a degrau | Modelo linear de 2 graus de liberdade (frequência natural e amortecimento) | Amortecimento ~1 previsto; sobressinal observado abaixo de 0,5% de 30 a 70 km/h (degrau de 0,4 g) |
| Aceleração lateral máxima | Capacidade de aderência de cada eixo com as cargas do TLLTD (1,49 g) | 1,336 g a 40 km/h; a diferença é a tração que a traseira gasta para manter a velocidade contra o arrasto das rodas esterçadas |
| Gradiente de subesterço | Teoria linear com Mz nas cargas estáticas | Simulação ligeiramente acima, pela sensibilidade do pneu à carga, como esperado |
| Efeito do peso na frente | Teoria: mais peso na frente = mais subesterço | 44% neutro; 54% subesterço |
| Efeito do TLLTD | Teoria: mais transferência na frente = mais subesterço | Mesma curva: α_f − α_r = −1,28° com TLLTD 0,42 e +9,69° com 0,62. No skidpad, TLLTD 0,65 dá erro lateral rms 0,574 m contra 0,433 m com 0,52 |

## 5.2 Contra conta manual

| Verificação | Resultado |
|---|---|
| Transferência de carga | Soma das cargas = m·g; divisão por TLLTD e por eixo exatas |
| Downforce | Cresce com v²; ½·1,2·3,0·8,33² = 125 N a 30 km/h; divisão pelo centro de pressão exata |
| Torque das cargas verticais (KPI + caster) | Igual à fórmula de Gillespie (erro < 10⁻⁶ N·m); centraliza para os dois lados; caster se cancela com cargas iguais |
| Atrito da cremalheira | Acrescenta exatamente 2 × atrito à diferença entre ida e volta |
| Trail mecânico | 228,6·tan(4,5°) = 17,99 mm |
| Ackermann | 100% satisfaz cot(δ_ext) − cot(δ_int) = t/L; 0% dá rodas paralelas; média preservada |

## 5.3 Piloto automático

| Prova | Erro lateral máximo | Observação |
|---|---|---|
| Skidpad, 30 km/h | 0,159 m | ay 0,77 g (teoria v²/R: 0,78 g) |
| Skidpad, 40 km/h | 0,435 m | ay 1,34 g, perto do limite |
| Slalom 9 m, 25 km/h | 0,404 m | Passa a 1,09 m dos cones |
| Suavidade do torque | Ruído (2ª diferença) 0,45% da amplitude | Sem serrilhado |

## 5.4 Resultados da análise (setup padrão)

| Métrica | Valor |
|---|---|
| Gradiente de subesterço a 40 km/h | 0,138 °/g (quase neutro) |
| ay máximo a 40 km/h / 70 km/h | 1,336 g / 1,373 g |
| Volta no Skidpad estimada | 5,24 s |
| Torque no batente a 10 km/h | 3,44 N·m (0,13 N·m de KPI + caster) |
| Degrau 0,4 g: tempo de resposta a 30 / 50 / 70 km/h | 58 / 83 / 111 ms |

## 5.5 O que ainda não foi validado

- **Pneu:** os coeficientes são ordens de grandeza; não há dados do TTC.
- **Correlação com o carro:** nenhuma comparação com telemetria real ainda (o passo mais importante, ver
  [roadmap](07-limitacoes-e-roadmap.md)).
- **Tempo de resposta transitória:** sem comprimento de relaxação do pneu, a resposta tende a ser mais rápida
  que a real.
- **Windows:** o instalador é gerado e compilado pelo GitHub Actions, mas os testes manuais da interface foram
  feitos no Linux.
