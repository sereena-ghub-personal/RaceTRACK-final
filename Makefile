# Makefile for LaTeX report compilation
# Requires: pdflatex (from texlive or similar)

TEX      = pdflatex
TEXFLAGS = -interaction=nonstopmode -halt-on-error
DOC      = report

.PHONY: all clean distclean view

all: $(DOC).pdf

$(DOC).pdf: $(DOC).tex track.jpeg robot.jpeg
	$(TEX) $(TEXFLAGS) $(DOC).tex
	$(TEX) $(TEXFLAGS) $(DOC).tex

clean:
	rm -f $(DOC).aux $(DOC).log $(DOC).out $(DOC).toc $(DOC).lof $(DOC).lot
	rm -f $(DOC).fls $(DOC).fdb_latexmk $(DOC).synctex.gz
	rm -f texput.log

distclean: clean
	rm -f $(DOC).pdf

view: $(DOC).pdf
	@if command -v xdg-open >/dev/null 2>&1; then \
		xdg-open $(DOC).pdf; \
	elif command -v open >/dev/null 2>&1; then \
		open $(DOC).pdf; \
	else \
		echo "Cannot find PDF viewer. Please open $(DOC).pdf manually."; \
	fi
