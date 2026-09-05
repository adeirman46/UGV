# The technical reference, as a PDF.
#
#   make            build ugv.pdf and copy it to docs/
#   make clean      remove the intermediate files
#
# Two pdflatex passes, always. The table of contents and every cross-reference
# need the second one: a single run produces a document with "??" wherever a
# reference should be, which looks like a broken build and is not.

TEX     := ugv.tex
PDF     := ugv.pdf
OUTDIR  := ..
LATEX   := pdflatex -interaction=nonstopmode -file-line-error

.PHONY: all clean

all: $(PDF)
	@cp -f $(PDF) $(OUTDIR)/$(PDF)
	@echo "docs/$(PDF)  ($$(pdfinfo $(PDF) 2>/dev/null | awk '/Pages/{print $$2}') pages)"

$(PDF): $(TEX)
	@$(LATEX) $(TEX) > /dev/null || (grep -E '^\./|^!' $(basename $(TEX)).log | head -20; exit 1)
	@$(LATEX) $(TEX) > /dev/null
	@# Warn about the one thing worth warning about. Overfull boxes are cosmetic;
	@# an unresolved reference means a section was renamed and a link now goes
	@# nowhere, which a reader discovers and the author does not.
	@if grep -q "undefined references" $(basename $(TEX)).log; then \
	  echo "WARNING: undefined references — a \\ref or \\label is wrong"; fi

clean:
	@rm -f *.aux *.log *.out *.toc *.fdb_latexmk *.fls $(PDF)
