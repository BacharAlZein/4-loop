"""Small python-docx engine that edits the FYP1 Word report in its own house style.

FYP1.docx conventions (measured): body = Times New Roman 12 pt, justified, set on the runs; headings use the
built-in Heading 1-4 styles with Times New Roman runs and manual numbering ("IV.1.2 ..."); captions are centred
bold 12 pt ("Table II.1: ..."); tables have a grey (#efefef) bold header row, 10.5 pt text and thin rules.

Equations are written in Word's linear (UnicodeMath) format inside their own centred paragraph, with the equation
number after a right tab; scripts/finish_report.ps1 then converts each one into a native Word equation (OMML).
"""

from __future__ import annotations

import copy
import json
from pathlib import Path

from docx import Document
from docx.enum.table import WD_TABLE_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH, WD_BREAK, WD_TAB_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor
from docx.text.paragraph import Paragraph

FONT = "Times New Roman"


def _font(run, size=12, bold=None, italic=None, color=None):
    run.font.name = FONT
    rpr = run._r.get_or_add_rPr()
    rf = rpr.find(qn("w:rFonts"))
    if rf is None:
        rf = OxmlElement("w:rFonts")
        rpr.insert(0, rf)
    for a in ("w:ascii", "w:hAnsi", "w:cs", "w:eastAsia"):
        rf.set(qn(a), FONT)
    run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    if italic is not None:
        run.italic = italic
    if color:
        run.font.color.rgb = RGBColor.from_string(color)


class Report:
    def __init__(self, src: Path):
        self.doc = Document(str(src))
        self.equations: list[dict] = []
        self.cursor: Paragraph | None = None

    # ------------------------------------------------------------------ locating
    def find(self, startswith: str, style: str | None = None, nth: int = 0) -> Paragraph:
        hits = [p for p in self.doc.paragraphs
                if p.text.strip().startswith(startswith) and (style is None or p.style.name == style)]
        if len(hits) <= nth:
            raise KeyError(f"paragraph not found: {startswith!r}")
        return hits[nth]

    def after_table(self, index: int) -> Paragraph:
        """The paragraph that follows the index-th table of the document (creates one if needed)."""
        t = self.doc.tables[index]._tbl
        nxt = t.getnext()
        if nxt is None or nxt.tag != qn("w:p"):
            nxt = OxmlElement("w:p")
            t.addnext(nxt)
        return Paragraph(nxt, self.doc.paragraphs[0]._parent)

    def before(self, startswith: str, style: str | None = None):
        """Insert subsequent content immediately before the paragraph that starts with `startswith`."""
        target = self.find(startswith, style)
        prev = target._p.getprevious()
        if prev is None or prev.tag != qn("w:p"):
            prev = OxmlElement("w:p")
            target._p.addprevious(prev)
        self.cursor = Paragraph(prev, target._parent)
        return self

    def at(self, par: Paragraph):
        """Subsequent add_* calls insert after `par`, in order."""
        self.cursor = par
        return self

    def _new_after(self, par: Paragraph) -> Paragraph:
        p = OxmlElement("w:p")
        par._p.addnext(p)
        return Paragraph(p, par._parent)

    def _advance(self, p: Paragraph) -> Paragraph:
        self.cursor = p
        return p

    def _move_after_cursor(self, element):
        self.cursor._p.addnext(element)

    # ------------------------------------------------------------------ text
    def set_text(self, par: Paragraph, text: str, size=12, bold=None, align=None):
        """Replace a paragraph's text, keeping its paragraph properties."""
        for r in list(par.runs):
            r._r.getparent().remove(r._r)
        for h in par._p.findall(qn("w:hyperlink")):
            par._p.remove(h)
        self._runs(par, text, size, bold)
        if align is not None:
            par.alignment = align
        return par

    @staticmethod
    def _runs(par, text, size=12, bold=None):
        """**bold** and *italic* spans."""
        import re
        for tok in re.split(r"(\*\*[^*]+\*\*|\*[^*]+\*)", text):
            if not tok:
                continue
            if tok.startswith("**"):
                _font(par.add_run(tok[2:-2]), size, True if bold is None else bold)
            elif tok.startswith("*") and len(tok) > 2:
                _font(par.add_run(tok[1:-1]), size, bold, italic=True)
            else:
                _font(par.add_run(tok), size, bold)

    def heading(self, text: str, level: int):
        p = self._new_after(self.cursor)
        p.style = self.doc.styles[f"Heading {level}"]
        _font(p.add_run(text), {1: 20, 2: 16, 3: 14, 4: 12}[level], bold=level >= 4 or None)
        return self._advance(p)

    def para(self, text: str = "", align=WD_ALIGN_PARAGRAPH.JUSTIFY, size=12, bold=None, space_after=6):
        p = self._new_after(self.cursor)
        p.style = self.doc.styles["normal"]
        p.alignment = align
        p.paragraph_format.space_after = Pt(space_after)
        if text:
            self._runs(p, text, size, bold)
        return self._advance(p)

    def bullets(self, items: list[str], size=12):
        for it in items:
            p = self.para("", size=size, space_after=3, align=WD_ALIGN_PARAGRAPH.LEFT)
            p.paragraph_format.left_indent = Cm(0.9)
            p.paragraph_format.first_line_indent = Cm(-0.5)
            _font(p.add_run("•\t"), size)
            p.paragraph_format.tab_stops.add_tab_stop(Cm(0.9))
            self._runs(p, it, size)
        return self.cursor

    def note(self, text: str):
        """Shaded call-out box (used for the scope-change notice)."""
        p = self.para(text)
        ppr = p._p.get_or_add_pPr()
        shd = OxmlElement("w:shd")
        shd.set(qn("w:val"), "clear")
        shd.set(qn("w:fill"), "F2F4F7")
        bdr = OxmlElement("w:pBdr")
        for side in ("top", "left", "bottom", "right"):
            e = OxmlElement(f"w:{side}")
            e.set(qn("w:val"), "single")
            e.set(qn("w:sz"), "6")
            e.set(qn("w:space"), "6")
            e.set(qn("w:color"), "8A9099")
            bdr.append(e)
        ppr.append(bdr)
        ppr.append(shd)
        p.paragraph_format.left_indent = Cm(0.3)
        p.paragraph_format.right_indent = Cm(0.3)
        return p

    def caption(self, text: str):
        return self.para(text, align=WD_ALIGN_PARAGRAPH.CENTER, bold=True, space_after=10)

    def page_break(self):
        p = self.para("")
        p.add_run().add_break(WD_BREAK.PAGE)
        return p

    # ------------------------------------------------------------------ equations
    def equation(self, linear: str, number: str):
        """Centred display equation in UnicodeMath linear form + right-aligned number; built up by Word later."""
        p = self.para("", align=WD_ALIGN_PARAGRAPH.LEFT, space_after=8)
        p.paragraph_format.space_before = Pt(4)
        ts = p.paragraph_format.tab_stops
        ts.add_tab_stop(Cm(8.25), WD_TAB_ALIGNMENT.CENTER)
        ts.add_tab_stop(Cm(16.5), WD_TAB_ALIGNMENT.RIGHT)
        _font(p.add_run("\t"), 12)
        _font(p.add_run(linear), 12)
        _font(p.add_run(f"\t({number})"), 12)
        self.equations.append({"linear": linear, "number": number})
        return p

    # ------------------------------------------------------------------ tables
    def table(self, rows: list[list[str]], widths_cm: list[float], caption: str | None = None, size=10.5,
              bold_first_col=False, align_cols: dict | None = None):
        if caption:
            self.caption(caption).paragraph_format.keep_with_next = True   # never strand a caption
        t = self.doc.add_table(rows=len(rows), cols=len(rows[0]))
        t.alignment = WD_TABLE_ALIGNMENT.CENTER
        tblPr = t._tbl.tblPr
        lay = OxmlElement("w:tblLayout")
        lay.set(qn("w:type"), "fixed")
        tblPr.append(lay)
        borders = OxmlElement("w:tblBorders")
        for side, sz, col in (("top", 8, "000000"), ("bottom", 8, "000000"), ("insideH", 4, "B9BEC5")):
            e = OxmlElement(f"w:{side}")
            e.set(qn("w:val"), "single")
            e.set(qn("w:sz"), str(sz))
            e.set(qn("w:space"), "0")
            e.set(qn("w:color"), col)
            borders.append(e)
        tblPr.append(borders)
        align_cols = align_cols or {}
        for i, row in enumerate(rows):
            for j, txt in enumerate(row):
                c = t.cell(i, j)
                c.width = Cm(widths_cm[j])
                tcpr = c._tc.get_or_add_tcPr()
                mar = OxmlElement("w:tcMar")
                for side in ("top", "bottom", "left", "right"):
                    e = OxmlElement(f"w:{side}")
                    e.set(qn("w:w"), "60" if side in ("top", "bottom") else "90")
                    e.set(qn("w:type"), "dxa")
                    mar.append(e)
                tcpr.append(mar)
                if i == 0:
                    shd = OxmlElement("w:shd")
                    shd.set(qn("w:val"), "clear")
                    shd.set(qn("w:fill"), "EFEFEF")
                    tcpr.append(shd)
                p = c.paragraphs[0]
                p.paragraph_format.space_after = Pt(0)
                p.alignment = WD_ALIGN_PARAGRAPH.CENTER if (i == 0 or align_cols.get(j) == "c") else WD_ALIGN_PARAGRAPH.LEFT
                self._runs(p, str(txt), size, True if (i == 0 or (bold_first_col and j == 0)) else None)
        # header row repeats on page breaks
        trpr = t.rows[0]._tr.get_or_add_trPr()
        h = OxmlElement("w:tblHeader")
        h.set(qn("w:val"), "true")
        trpr.append(h)
        self._move_after_cursor(t._tbl)
        # a paragraph after the table becomes the new cursor (keeps following text out of the table)
        p = OxmlElement("w:p")
        t._tbl.addnext(p)
        self.cursor = Paragraph(p, self.cursor._parent)
        return t

    # ------------------------------------------------------------------ figures
    def figure(self, image: Path, width_cm: float, caption: str):
        if not Path(image).exists():
            self.missing = getattr(self, "missing", []) + [str(image)]
            return self.para(f"[figure not generated yet: {Path(image).name}]", align=WD_ALIGN_PARAGRAPH.CENTER)
        p = self.para("", align=WD_ALIGN_PARAGRAPH.CENTER, space_after=2)
        p.paragraph_format.keep_with_next = True
        p.add_run().add_picture(str(image), width=Cm(width_cm))
        self.caption(caption)
        return p

    # ------------------------------------------------------------------ save
    def save(self, out: Path):
        self.doc.save(str(out))
        out.with_suffix(".equations.json").write_text(json.dumps(self.equations, ensure_ascii=False, indent=1),
                                                      encoding="utf-8")
