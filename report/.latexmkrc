# latexmk settings for the report: PDF output, build files next to the source.
$pdf_mode = 1;
$pdflatex = 'pdflatex -interaction=nonstopmode -halt-on-error -synctex=1 %O %S';
# -pvc (watch mode): rebuild on every save, without opening a viewer
$pdf_previewer = 'true';
