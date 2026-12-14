# docs/autonomy: the autonomous system, as built on 2026-12-13.
#   make            autonomy.pdf (tectonic if installed, else latexmk / pdflatex)
#   make figures    regenerate figures/ from the code + data/ (needs matplotlib: run in the stack container)
TEX := autonomy.tex

autonomy.pdf: $(TEX) $(wildcard figures/*)
	@if command -v tectonic >/dev/null 2>&1; then tectonic $(TEX); \
	elif command -v latexmk >/dev/null 2>&1; then latexmk -pdf -interaction=nonstopmode $(TEX); \
	else pdflatex -interaction=nonstopmode $(TEX) && pdflatex -interaction=nonstopmode $(TEX); fi

figures:
	python3 make_figures.py --data data

.PHONY: figures
