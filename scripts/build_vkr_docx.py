#!/usr/bin/env python3
"""Build a styled DOCX export of the current Chapter 2 Markdown source.

The Markdown source remains authoritative. Pandoc converts equations to Word
Office Math (OMML); python-docx creates a stable reference style and applies
table/layout refinements after conversion.
"""
from __future__ import annotations

import argparse
import re
import shutil
import subprocess
import tempfile
from pathlib import Path

from docx import Document
from docx.enum.section import WD_SECTION
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt


def set_run_font(run, name: str = "Times New Roman", size: float = 14, bold=None):
    run.font.name = name
    run.font.size = Pt(size)
    if bold is not None:
        run.bold = bold
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    for attr in ("ascii", "hAnsi", "cs", "eastAsia"):
        rfonts.set(qn(f"w:{attr}"), name)


def set_style_font(style, name: str, size: float, bold=False):
    style.font.name = name
    style.font.size = Pt(size)
    style.font.bold = bold
    rpr = style._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    for attr in ("ascii", "hAnsi", "cs", "eastAsia"):
        rfonts.set(qn(f"w:{attr}"), name)


def add_page_field(paragraph):
    run = paragraph.add_run()
    set_run_font(run, size=10)
    begin = OxmlElement("w:fldChar")
    begin.set(qn("w:fldCharType"), "begin")
    instr = OxmlElement("w:instrText")
    instr.set(qn("xml:space"), "preserve")
    instr.text = " PAGE "
    separate = OxmlElement("w:fldChar")
    separate.set(qn("w:fldCharType"), "separate")
    text = OxmlElement("w:t")
    text.text = "1"
    end = OxmlElement("w:fldChar")
    end.set(qn("w:fldCharType"), "end")
    run._r.extend([begin, instr, separate, text, end])


def make_reference_docx(path: Path):
    doc = Document()
    section = doc.sections[0]
    section.page_width = Cm(21.0)
    section.page_height = Cm(29.7)
    # Working margins are provisional until checked against the department's STP.
    section.top_margin = Cm(2.0)
    section.bottom_margin = Cm(2.0)
    section.left_margin = Cm(2.5)
    section.right_margin = Cm(1.5)
    section.header_distance = Cm(1.0)
    section.footer_distance = Cm(1.0)

    normal = doc.styles["Normal"]
    set_style_font(normal, "Times New Roman", 14)
    normal.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    normal.paragraph_format.first_line_indent = Cm(1.25)
    normal.paragraph_format.line_spacing = 1.5
    normal.paragraph_format.space_before = Pt(0)
    normal.paragraph_format.space_after = Pt(0)
    normal.paragraph_format.widow_control = True

    for name in ("Title", "Subtitle"):
        if name in doc.styles:
            set_style_font(doc.styles[name], "Times New Roman", 14, name == "Title")
    for name, align, before, after in (
        ("Heading 1", WD_ALIGN_PARAGRAPH.CENTER, 18, 12),
        ("Heading 2", WD_ALIGN_PARAGRAPH.LEFT, 12, 6),
        ("Heading 3", WD_ALIGN_PARAGRAPH.LEFT, 10, 4),
        ("Heading 4", WD_ALIGN_PARAGRAPH.LEFT, 8, 3),
    ):
        style = doc.styles[name]
        set_style_font(style, "Times New Roman", 14, True)
        style.paragraph_format.alignment = align
        style.paragraph_format.first_line_indent = Cm(0)
        style.paragraph_format.line_spacing = 1.0
        style.paragraph_format.space_before = Pt(before)
        style.paragraph_format.space_after = Pt(after)
        style.paragraph_format.keep_with_next = True
        style.paragraph_format.keep_together = True

    if "Caption" in doc.styles:
        set_style_font(doc.styles["Caption"], "Times New Roman", 12, False)
        doc.styles["Caption"].paragraph_format.first_line_indent = Cm(0)

    footer = section.footer.paragraphs[0]
    footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
    add_page_field(footer)

    doc.core_properties.title = "Глава 2. Электропривод мини-ГЭС"
    doc.core_properties.subject = "Рабочая редакция главы 2 ВКР"
    doc.core_properties.author = ""
    doc.save(path)


def refine_tables(docx_path: Path):
    doc = Document(docx_path)
    for table in doc.tables:
        table.style = "Table Grid"
        table.autofit = True
        for row_idx, row in enumerate(table.rows):
            if row_idx == 0:
                trpr = row._tr.get_or_add_trPr()
                tbl_header = OxmlElement("w:tblHeader")
                tbl_header.set(qn("w:val"), "true")
                trpr.append(tbl_header)
            for cell in row.cells:
                cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
                for paragraph in cell.paragraphs:
                    paragraph.paragraph_format.first_line_indent = Cm(0)
                    paragraph.paragraph_format.left_indent = Cm(0)
                    paragraph.paragraph_format.right_indent = Cm(0)
                    paragraph.paragraph_format.space_before = Pt(0)
                    paragraph.paragraph_format.space_after = Pt(0)
                    paragraph.paragraph_format.line_spacing = 1.0
                    paragraph.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.LEFT
                    for run in paragraph.runs:
                        set_run_font(run, size=9.5, bold=(row_idx == 0 and run.bold))
    doc.save(docx_path)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    source = args.source.resolve()
    output = args.output.resolve()
    if not source.is_file():
        raise SystemExit(f"Markdown source not found: {source}")
    if shutil.which("pandoc") is None:
        raise SystemExit("pandoc is required to build DOCX with editable equations")

    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="vkr-docx-") as tmp:
        reference = Path(tmp) / "reference.docx"
        make_reference_docx(reference)
        command = [
            "pandoc",
            str(source),
            "--from=markdown+tex_math_single_backslash+tex_math_dollars+pipe_tables+fenced_code_blocks+strikeout+smart",
            "--to=docx",
            "--standalone",
            f"--reference-doc={reference}",
            "--metadata", "lang:ru-RU",
            "--metadata", "title:Глава 2. Электропривод мини-ГЭС",
            "--output", str(output),
        ]
        subprocess.run(command, check=True)
    refine_tables(output)

    # Guard against accidentally exporting an outdated or truncated source.
    check = Document(output)
    full_text = "\n".join(p.text for p in check.paragraphs)
    if "2.14 Выводы по расчёту" not in full_text:
        raise SystemExit("DOCX validation failed: final section 2.14 is missing")
    if "GEFRAN LT67" not in full_text or "Encoder PMSM" not in full_text:
        raise SystemExit("DOCX validation failed: the accepted two-sensor architecture is missing")
    if not check.tables:
        raise SystemExit("DOCX validation failed: expected tables were not converted")
    print(f"Built {output} ({output.stat().st_size} bytes, {len(check.tables)} tables)")


if __name__ == "__main__":
    main()
