# The reverse-engineering report, as a PDF.
#
#   make            build RE_UART_CH32V003.pdf
#   make clean      remove the intermediate files
#
# Two pdflatex passes, always: the table of contents and every cross-reference need the second one.
# Figures come from ../img/, written by ../uart_reverse.ipynb.

TEX     := re_uart_report.tex
PDF     := RE_UART_CH32V003.pdf
LATEX   := pdflatex -interaction=nonstopmode -file-line-error

.PHONY: all clean

all: $(PDF)

$(PDF): $(TEX) $(wildcard ../img/*.png)
	@$(LATEX) $(TEX) > /dev/null || (grep -E '^\./|^!' $(basename $(TEX)).log | head -20; exit 1)
	@$(LATEX) $(TEX) > /dev/null
	@mv -f $(basename $(TEX)).pdf $(PDF)
	@if grep -q "undefined references" $(basename $(TEX)).log; then \
	  echo "WARNING: undefined references: a \\ref or \\label is wrong"; fi
	@echo "$(PDF)  ($$(pdfinfo $(PDF) 2>/dev/null | awk '/Pages/{print $$2}') pages)"

clean:
	@rm -f *.aux *.log *.out *.toc *.fdb_latexmk *.fls $(PDF)
