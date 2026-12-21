# ApexFSAE

Simulador de direção e dinâmica lateral para os protótipos da **Fórmula Route UFSCar**: forças em cada pneu,
transferência de carga, geometria da direção e o torque que o piloto sente no volante, em tempo real, para comparar
setups antes da manufatura.

**Versão atual: v0.2.0** — [baixar](https://github.com/DaniloSelliJunior/apexfsae/releases/latest) ·
[o que mudou](CHANGELOG.md) · [estado da release](docs/releases.md#estado-da-versão-atual)

## O que ele faz

- Simula o carro no **Skidpad** e no **Slalom** com **piloto automático**, ou dirigido pelo mouse/teclado.
- Todos os parâmetros editáveis: direção (Ackermann, steering ratio, caster, KPI, scrub, atrito da cremalheira),
  massa e geometria, TLLTD, pneu, trem de força e asa opcional. Setups salvos em arquivo e restaurados ao abrir.
- **Análise A × B:** manobras padronizadas (ISO 4138 e ISO 7401) em dois setups, com gradiente de subesterço, ay
  máximo, peso da direção, torque no grampo, tempo de resposta e tempo de Skidpad estimado.
- Telemetria ao vivo, gráfico Fy × α de cada pneu e exportação em CSV.

Os resultados servem para **comparar setups e ver tendências**. Valores absolutos dependem de calibrar o pneu e de
correlacionar com a telemetria do carro ([limitações](docs/07-limitacoes-e-roadmap.md)).

## Instalar

| Sistema | Arquivo em [Releases](https://github.com/DaniloSelliJunior/apexfsae/releases/latest) |
|---|---|
| Windows | `ApexFSAE_<versão>_x64-setup.exe` (no aviso do Windows: *Mais informações* → *Executar assim mesmo*) |
| Fedora | `.rpm` → `sudo dnf install ./ApexFSAE-<versão>-1.x86_64.rpm` |
| Ubuntu/Debian | `.deb` → `sudo apt install ./ApexFSAE_<versão>_amd64.deb` |
| Qualquer Linux | `.AppImage` → `chmod +x` e executar |

## Documentação

| | |
|---|---|
| [Visão geral](docs/01-visao-geral.md) | O que cada tela faz e como usar |
| [Modelo físico](docs/02-modelo-fisico.md) | Todas as equações |
| [Parâmetros](docs/03-parametros.md) | Cada entrada: unidade, padrão, faixa e quem da equipe fornece |
| [Piloto e análise](docs/04-piloto-e-analise.md) | Pure Pursuit e cada métrica da análise A × B |
| [Validação](docs/05-validacao.md) | O que foi verificado e com quais números |
| [Arquitetura](docs/06-arquitetura.md) | Código, comandos, formatos de setup e CSV |
| [Limitações e roadmap](docs/07-limitacoes-e-roadmap.md) | O que falta e o plano das próximas versões |
| [Releases](docs/releases.md) | Estado da versão e como lançar a próxima |

## Desenvolvimento

**Pré-requisitos (uma vez só):**

- Rust: `curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh`
- Node.js 20 ou mais novo
- Bibliotecas do sistema:
  - Fedora: `sudo dnf install webkit2gtk4.1-devel openssl-devel curl wget file libappindicator-gtk3-devel librsvg2-devel libxdo-devel`
    e `sudo dnf group install "c-development"`
  - Ubuntu/Debian: `sudo apt install libwebkit2gtk-4.1-dev build-essential curl wget file libxdo-dev libssl-dev libayatana-appindicator3-dev librsvg2-dev`
  - Windows: Visual Studio Build Tools ("Desenvolvimento para desktop com C++") e WebView2 (já vem no Windows 11)

**Rodar e compilar:**

```bash
git clone https://github.com/DaniloSelliJunior/apexfsae
cd apexfsae
npm install
npm run tauri dev      # modo de desenvolvimento (1ª compilação leva alguns minutos)
npm run tauri build    # executável e instaladores em src-tauri/target/release/bundle/
```

**Só a física (sem interface):**

```bash
cd src-tauri
cargo test --no-default-features                            # 70 testes
cargo run --release --no-default-features --example analise # análise do setup padrão
```

Os instaladores oficiais saem do GitHub Actions: ver [como lançar uma versão](docs/releases.md#como-lançar-uma-versão).

**Ao mudar o código, atualize a documentação no mesmo commit** (ver [docs/README.md](docs/README.md#como-manter-esta-documentação)).
