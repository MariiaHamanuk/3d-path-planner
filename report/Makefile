# Builds the report. `make` once, `make watch` rebuilds on every change of report.tex.
# Needs: latexmk texlive-latex-recommended texlive-latex-extra texlive-publishers texlive-pictures
.PHONY: all watch clean

all:
	latexmk report.tex

watch:
	latexmk -pvc report.tex

clean:
	latexmk -C
