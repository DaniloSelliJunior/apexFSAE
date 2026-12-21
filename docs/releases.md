# Releases

Download da versão mais recente: **https://github.com/DaniloSelliJunior/apexfsae/releases/latest**

O histórico de mudanças de cada versão está no [CHANGELOG](../CHANGELOG.md).

## Estado da versão atual

**v0.2.0 — publicada em 20/12/2026**

| Aspecto | Estado |
|---|---|
| Instaladores | Windows (`-setup.exe` e `.msi`) e Linux (`.rpm`, `.deb`, `.AppImage`), gerados pelo GitHub Actions |
| Física | Verificada contra a teoria e contas manuais; 70 testes automáticos passando ([Validação](05-validacao.md)) |
| Uso recomendado | **Comparar setups e ver tendências** de geometria de direção, massa e transferência de carga |
| Valores absolutos | Não confiáveis ainda: pneu sem dados medidos e sem correlação com o carro |
| Parâmetros | Valores típicos de FSAE; ainda não são os do carro da Route |
| Testado em | Linux (interface e instaladores). Windows: compilado pelo GitHub Actions, sem teste manual da interface registrado |
| Problemas conhecidos | Aviso do Windows ao instalar (sem assinatura digital); ver também [Limitações](07-limitacoes-e-roadmap.md) |

**Próxima versão planejada:** v0.3.0 — dados da Route, curva de direção importada e correlação com a telemetria
([roadmap](07-limitacoes-e-roadmap.md#72-roadmap)).

## Numeração das versões

`MAIOR.MENOR.CORREÇÃO` (versionamento semântico):

- **CORREÇÃO** (0.2.**1**): corrigiu um erro, sem mudar o que o programa faz.
- **MENOR** (0.**3**.0): funcionalidade nova ou mudança de modelo físico.
- **MAIOR** (**1**.0.0): quando o simulador estiver correlacionado com o carro e a equipe puder usar os valores
  absolutos. Até lá a versão fica em 0.x.

Um arquivo de setup salvo numa versão continua abrindo nas seguintes: campos novos recebem o valor padrão.

## Como lançar uma versão

1. **CHANGELOG:** mova o bloco *[Não lançado]* para uma seção nova com o número e a data da versão.
2. **Número da versão** nos três arquivos (precisam ser iguais):
   - `src-tauri/tauri.conf.json` → `"version"`
   - `src-tauri/Cargo.toml` → `version`
   - `package.json` → `"version"`
3. **Estado da versão** nesta página: atualize a tabela acima. Gere o PDF técnico da versão ([como](pdf/README.md)).
4. Commit e push para `main`. Espere o workflow **Testes** ficar verde em *Actions*.
5. **Gerar os instaladores:** *Actions → Release → Run workflow → Run workflow*. Leva ~15 minutos.
6. **Publicar:** em *Releases* aparece o rascunho *ApexFSAE vX.Y.Z* com 5 arquivos. Clique no lápis, cole no texto
   da release as mudanças daquela versão (do CHANGELOG), deixe *Release label* em **None** e clique em
   **Publish release**.
7. Avise a equipe com o link `releases/latest`.

Se algo der errado com uma versão publicada, lance uma correção (0.2.**1**) em vez de apagar a release.

## Qual arquivo baixar

| Sistema | Arquivo | Como instalar |
|---|---|---|
| Windows | `ApexFSAE_X.Y.Z_x64-setup.exe` | Dois cliques. No aviso azul: *Mais informações* → *Executar assim mesmo* |
| Windows (TI gerenciada) | `ApexFSAE_X.Y.Z_x64_en-US.msi` | Mesmo instalador em formato `.msi` |
| Fedora | `ApexFSAE-X.Y.Z-1.x86_64.rpm` | `sudo dnf install ./ApexFSAE-X.Y.Z-1.x86_64.rpm` |
| Ubuntu/Debian | `ApexFSAE_X.Y.Z_amd64.deb` | `sudo apt install ./ApexFSAE_X.Y.Z_amd64.deb` |
| Qualquer Linux | `ApexFSAE_X.Y.Z_amd64.AppImage` | `chmod +x` e executar |
