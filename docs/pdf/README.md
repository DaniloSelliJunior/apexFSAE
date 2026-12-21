# PDF técnico

[`ApexFSAE-documentacao-tecnica-v0.2.0.pdf`](ApexFSAE-documentacao-tecnica-v0.2.0.pdf) — documento completo para a
equipe: resumo, uso, modelo físico com exemplos numéricos, análise A × B, parâmetros, validação, release e roadmap.

## Como gerar de novo (a cada versão)

Precisa de XeLaTeX (TeX Live com `fontspec`, `unicode-math`, `tcolorbox`), da fonte Inter e de Python com matplotlib.

```bash
cd src-tauri && cargo run --release --no-default-features --example dados_pdf && cd ../docs/pdf
python3 graficos.py                     # gera as figuras fig_*.pdf a partir de dados.json
xelatex main.tex && xelatex main.tex    # duas passadas: sumário e número de páginas
mv main.pdf ApexFSAE-documentacao-tecnica-vX.Y.Z.pdf
```

Antes de gerar: atualize no `main.tex` a versão (capa e cabeçalho em `template.tex`), os números citados no texto
(conferir com `cargo test -- --nocapture` e o exemplo `analise`) e as capturas de tela `print_*.png` se a interface mudou.
