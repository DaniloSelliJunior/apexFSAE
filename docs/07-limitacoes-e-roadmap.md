# 7. Limitações e roadmap

## 7.1 O que o modelo não representa (v0.2.0)

| Limitação | Efeito nos resultados | Resolve em |
|---|---|---|
| Pneu sem dados medidos (coeficientes de ordem de grandeza) | Valores absolutos de g e N·m não são previsão do carro | Pneu calibrado (TTC) |
| Sem câmber nem rolagem | O ganho de câmber e o ângulo de rolagem, que pesam muito num FSAE, não aparecem | Suspensão completa |
| TLLTD é entrada, não sai de molas, barras e centros de rolagem | Não dá para avaliar diretamente uma troca de barra estabilizadora | Suspensão completa |
| Sem comprimento de relaxação do pneu | Resposta transitória (slalom, degrau) mais rápida que a real | Pneu calibrado |
| Steering ratio e Ackermann constantes no curso | Linkagens reais variam com o ângulo | Curva de direção |
| Diferencial só aberto, sem rotação das rodas | Autoblocante ou travado mudam bastante o comportamento em curva | Trem de força |
| KPI simplificado (só offset no solo) | Pode subestimar o efeito do KPI com scrub pequeno | Curva de direção / geometria detalhada |
| Sem torção do pneu parado | Torque de manobra parado subestimado | — |
| Downforce sem altura ao solo nem arfagem | Aero simplificado | Aero detalhada |
| Ângulo de deriva qualitativo abaixo de ~2 m/s | Manobra parada não é confiável | — |
| Instalador sem assinatura digital | Aviso do Windows ao instalar | Certificado (pago) |

## 7.2 Roadmap

Ordem pensada para aumentar a confiança nos números com o menor esforço. As versões são propostas: a prioridade
pode mudar conforme a equipe precisar. Itens feitos passam para o [CHANGELOG](../CHANGELOG.md).

### v0.3.0 — Dados da Route e correlação

- [ ] Preencher o setup padrão com os valores reais do carro da Route (ver quem fornece cada um em
      [Parâmetros](03-parametros.md)) e salvar como `apexfsae_setup_route.json`.
- [ ] **Curva de direção importada:** CSV com volante → roda interna e roda externa (do CAD ou de um software de
      cinemática), substituindo steering ratio e Ackermann constantes.
- [ ] **Correlação com telemetria:** importar um CSV do Route-Telemetry-Converter (skidpad real) e sobrepor ao
      simulado (volante, guinada, ay, velocidade).
- [ ] Medir e preencher o atrito da cremalheira.

### v0.4.0 — Pneu calibrado

- [ ] Importar coeficientes da Magic Formula ajustados com o TTC (lateral pura e combinada, Mz).
- [ ] Fator de escala do atrito para asfalto.
- [ ] Comprimento de relaxação do pneu.

### v0.5.0 — Suspensão

- [ ] Molas, barras estabilizadoras e centros de rolagem → TLLTD e ângulo de rolagem calculados.
- [ ] Câmber estático e ganho de câmber, com o efeito no pneu (depende do pneu da v0.4.0).

### Depois

- [ ] Diferencial autoblocante/travado, com dinâmica de rotação das rodas e curva de torque do motor.
- [ ] Diagrama MMM (Milliken Moment Method) e diagrama g-g na análise.
- [ ] Aerodinâmica com altura ao solo.
- [ ] Assinatura digital do instalador do Windows.

## 7.3 Como propor um item

Abra uma *issue* no GitHub (`Issues → New issue`) descrevendo o problema ou a necessidade da equipe. Ao planejar a
próxima versão, os itens escolhidos entram na seção correspondente acima.
