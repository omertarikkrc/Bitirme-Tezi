# UZB 4902E Interim Report (LaTeX)

| File | What it is |
|---|---|
| `main.tex` | Report text. Edit this file. |
| `itu-rapor.sty` | Template format (page, fonts, headings, captions, references). No need to edit. |
| `itu-aiaa.bst` | AIAA reference style as in the template examples. No need to edit. |
| `references.bib` | References. Can be replaced by a Zotero / Better BibTeX export (BibTeX format). |
| `figures/` | Figures (PDF), used with `\includegraphics{name}`. |
| `scripts/` | Python scripts that make the figures from `utils/sonuc_85.mat` and `utils/sonuc_warm.mat`. |

## Compile

- Overleaf: upload the whole `rapor` folder, set `main.tex` as the main file.
- On the computer (MiKTeX or TeX Live): `latexmk -pdf main.tex`
  or pdflatex → bibtex → pdflatex → pdflatex.

## Writing helpers

- `\figref{fig:x}` → "Fig. 1", `\eqnref{eq:x}` → "Eq. (1)", `\tabref{tab:x}` → "Table 1"
- `\plan{...}` gray notes show the planned content; delete them as the text is written.
- Figure axis labels: words and a unit after a comma, e.g. "Altitude, m" (template rule).

## Figures

The result figures are made from the MATLAB result files (run from the `rapor` folder):

```
python scripts/simulate.py ../utils/sonuc_85.mat ../utils/sonuc_warm.mat scripts/sim.npz
python scripts/check_constraints.py scripts/sim.npz scripts/derived.npz
python scripts/make_figures.py scripts/derived.npz ../utils/sonuc_85.mat ../utils/sonuc_warm.mat figures scripts/sim.npz
```

`simulate.py` flies the final MATLAB solution with the same RK4 steps as `run_simulation.m`
(touchdown error 0.515 mm, final mass 90 368.18 kg, same as MATLAB).
