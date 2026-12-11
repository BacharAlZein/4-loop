# Finish the generated FYP2 report in Microsoft Word (needs Word installed):
#   1. convert every linear-format equation (written in LaTeX: Word's Equation options must be set to
#      Conversions > LaTeX) written by scripts/build_fyp2_report.py into a native Word equation,
#   2. refresh the table of contents and all fields (page numbers),
#   3. save, and export a PDF next to the .docx.
# Usage:  powershell -ExecutionPolicy Bypass -File scripts\finish_report.ps1 -Docx "C:\full\path\FYP2_Report.docx"
param([Parameter(Mandatory = $true)][string]$Docx)

$ErrorActionPreference = "Stop"
$Docx = (Resolve-Path $Docx).Path
$eqFile = [IO.Path]::ChangeExtension($Docx, ".equations.json")
$eqs = Get-Content $eqFile -Raw -Encoding UTF8 | ConvertFrom-Json

$word = New-Object -ComObject Word.Application
$word.Visible = $false
$word.DisplayAlerts = 0
try {
    $doc = $word.Documents.Open($Docx)
    # index the equation paragraphs: text = TAB + linear + TAB + "(n)"
    $todo = @{}
    foreach ($e in $eqs) { $todo["`t" + $e.linear + "`t(" + $e.number + ")"] = $e }
    $built = 0
    foreach ($p in $doc.Paragraphs) {
        $t = $p.Range.Text.TrimEnd("`r", "`a")
        if ($todo.ContainsKey($t)) {
            $e = $todo[$t]
            $start = $p.Range.Start + 1
            $r = $doc.Range($start, $start + $e.linear.Length)
            $mr = $doc.OMaths.Add($r)          # returns the range now holding the math zone
            $mr.OMaths.Item(1).BuildUp()       # linear (UnicodeMath) -> professional layout
            $built++
            $todo.Remove($t)
        }
    }
    Write-Host "equations built: $built ; not found: $($todo.Count)"
    foreach ($k in $todo.Keys) { Write-Host "  missing: $k" }
    foreach ($toc in $doc.TablesOfContents) { $toc.Update() }
    $null = $doc.Fields.Update()
    $doc.Save()
    $pdf = [IO.Path]::ChangeExtension($Docx, ".pdf")
    $doc.SaveAs2([ref]$pdf, [ref]17)   # 17 = wdFormatPDF
    Write-Host "pages: $($doc.ComputeStatistics(2))"
    $doc.Close([ref]0)
    Write-Host "saved $Docx and $pdf"
}
finally {
    $word.Quit()
    [System.Runtime.InteropServices.Marshal]::ReleaseComObject($word) | Out-Null
}
