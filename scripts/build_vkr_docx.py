#!/usr/bin/env python3
"""Build a styled DOCX export from the active Chapter 2 Markdown source.

Markdown remains authoritative. Pandoc converts display/inline LaTeX to Word Office Math.
Pipe tables are inserted with python-docx to preserve table cell content.
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import tempfile
from pathlib import Path

from docx import Document
from docx.enum.table import WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.shared import Cm, Pt, RGBColor

PAGE_TEXT_WIDTH_CM = 17.0


def set_run_font(run, size=14, bold=None):
    run.font.name = "Times New Roman"
    run.font.size = Pt(size)
    run.font.color.rgb = RGBColor(0, 0, 0)
    if bold is not None:
        run.bold = bold
    rpr = run._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    for attr in ("ascii", "hAnsi", "cs", "eastAsia"):
        rfonts.set(qn("w:" + attr), "Times New Roman")


def set_style_font(style, size, bold=False):
    style.font.name = "Times New Roman"
    style.font.size = Pt(size)
    style.font.bold = bold
    style.font.color.rgb = RGBColor(0, 0, 0)
    rpr = style._element.get_or_add_rPr()
    rfonts = rpr.rFonts
    if rfonts is None:
        rfonts = OxmlElement("w:rFonts")
        rpr.insert(0, rfonts)
    for attr in ("ascii", "hAnsi", "cs", "eastAsia"):
        rfonts.set(qn("w:" + attr), "Times New Roman")


def add_page_field(paragraph):
    run = paragraph.add_run()
    set_run_font(run, 10)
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


def make_reference_docx(path):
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
    set_style_font(normal, 14)
    normal.paragraph_format.alignment = WD_ALIGN_PARAGRAPH.JUSTIFY
    normal.paragraph_format.first_line_indent = Cm(1.25)
    normal.paragraph_format.line_spacing = 1.5
    normal.paragraph_format.space_before = Pt(0)
    normal.paragraph_format.space_after = Pt(0)
    normal.paragraph_format.widow_control = True

    for name in ("Title", "Subtitle"):
        if name in doc.styles:
            set_style_font(doc.styles[name], 14, name == "Title")

    for name, align, before, after in (
        ("Heading 1", WD_ALIGN_PARAGRAPH.CENTER, 18, 12),
        ("Heading 2", WD_ALIGN_PARAGRAPH.LEFT, 12, 6),
        ("Heading 3", WD_ALIGN_PARAGRAPH.LEFT, 10, 4),
        ("Heading 4", WD_ALIGN_PARAGRAPH.LEFT, 8, 3),
    ):
        style = doc.styles[name]
        set_style_font(style, 14, True)
        style.paragraph_format.alignment = align
        style.paragraph_format.first_line_indent = Cm(0)
        style.paragraph_format.line_spacing = 1.0
        style.paragraph_format.space_before = Pt(before)
        style.paragraph_format.space_after = Pt(after)
        style.paragraph_format.keep_with_next = True
        style.paragraph_format.keep_together = True

    footer = section.footer.paragraphs[0]
    footer.alignment = WD_ALIGN_PARAGRAPH.CENTER
    add_page_field(footer)
    doc.core_properties.title = "Глава 2. Электропривод мини-ГЭС"
    doc.core_properties.subject = "Рабочая редакция главы 2 ВКР"
    doc.core_properties.author = ""
    doc.save(path)


def split_pipe_row(line):
    value = line.strip()
    if value.startswith("|"):
        value = value[1:]
    if value.endswith("|"):
        value = value[:-1]
    escaped_pipe = chr(92) + "|"
    token = chr(0) + "PIPE" + chr(0)
    value = value.replace(escaped_pipe, token)
    return [cell.strip().replace(token, "|") for cell in value.split("|")]


def is_separator_row(line):
    cells = split_pipe_row(line)
    if not cells:
        return False
    for cell in cells:
        probe = cell.replace(":", "").replace("-", "").strip()
        if probe or "-" not in cell:
            return False
    return True


def extract_pipe_tables(markdown):
    lines = markdown.splitlines()
    output = []
    tables = []
    i = 0
    while i < len(lines):
        if (
            lines[i].strip().startswith("|")
            and i + 1 < len(lines)
            and lines[i + 1].strip().startswith("|")
            and is_separator_row(lines[i + 1])
        ):
            header = split_pipe_row(lines[i])
            rows = [header]
            i += 2
            while i < len(lines) and lines[i].strip().startswith("|"):
                row = split_pipe_row(lines[i])
                if len(row) < len(header):
                    row.extend([""] * (len(header) - len(row)))
                elif len(row) > len(header):
                    row = row[:len(header)-1] + [" | ".join(row[len(header)-1:])]
                rows.append(row)
                i += 1
            marker = "DOCX_PIPE_TABLE_MARKER_" + str(len(tables)).zfill(2)
            tables.append(rows)
            output.append(marker)
        else:
            output.append(lines[i])
            i += 1
    return "\n".join(output), tables


def cell_plain_text(value):
    slash = chr(92)
    value = value.strip()
    value = value.replace(slash + "(", "").replace(slash + ")", "")
    value = value.replace(slash + "eta_{tr}", "ηtr")
    value = value.replace(slash + "eta_r", "ηr")
    value = value.replace(slash + "eta", "η")
    value = value.replace("**", "").replace("__", "")
    value = value.replace(chr(96), "")
    return value


def set_cell_shading(cell, fill):
    tc_pr = cell._tc.get_or_add_tcPr()
    shd = tc_pr.find(qn("w:shd"))
    if shd is None:
        shd = OxmlElement("w:shd")
        tc_pr.append(shd)
    shd.set(qn("w:fill"), fill)


def set_cell_margins(cell, value=70):
    tc_pr = cell._tc.get_or_add_tcPr()
    tc_mar = tc_pr.first_child_found_in("w:tcMar")
    if tc_mar is None:
        tc_mar = OxmlElement("w:tcMar")
        tc_pr.append(tc_mar)
    for edge in ("top", "start", "bottom", "end"):
        node = tc_mar.find(qn("w:" + edge))
        if node is None:
            node = OxmlElement("w:" + edge)
            tc_mar.append(node)
        node.set(qn("w:w"), str(value))
        node.set(qn("w:type"), "dxa")


def table_widths(ncols):
    profiles = {
        2: [4.5, 12.5],
        3: [4.0, 5.5, 7.5],
        4: [3.0, 2.4, 4.0, 7.6],
        5: [3.0, 3.0, 3.0, 3.0, 5.0],
    }
    return profiles.get(ncols, [PAGE_TEXT_WIDTH_CM / ncols] * ncols)


def insert_pipe_table(doc, marker, rows):
    marker_paragraph = next((p for p in doc.paragraphs if p.text.strip() == marker), None)
    if marker_paragraph is None:
        raise RuntimeError("Table marker not found: " + marker)

    ncols = len(rows[0])
    table = doc.add_table(rows=len(rows), cols=ncols)
    table.style = "Table Grid"
    table.autofit = False
    widths = table_widths(ncols)
    font_size = 8.5 if ncols >= 4 else 9.0

    for col_index, width in enumerate(widths):
        table.columns[col_index].width = Cm(width)

    for row_index, row_values in enumerate(rows):
        row = table.rows[row_index]
        if row_index == 0:
            tr_pr = row._tr.get_or_add_trPr()
            repeat = OxmlElement("w:tblHeader")
            repeat.set(qn("w:val"), "true")
            tr_pr.append(repeat)
        for col_index, value in enumerate(row_values):
            cell = row.cells[col_index]
            cell.width = Cm(widths[col_index])
            cell.vertical_alignment = WD_CELL_VERTICAL_ALIGNMENT.CENTER
            cell.text = cell_plain_text(value)
            if row_index == 0:
                set_cell_shading(cell, "E7E6E6")
            set_cell_margins(cell)
            for paragraph in cell.paragraphs:
                paragraph.paragraph_format.first_line_indent = Cm(0)
                paragraph.paragraph_format.left_indent = Cm(0)
                paragraph.paragraph_format.right_indent = Cm(0)
                paragraph.paragraph_format.space_before = Pt(0)
                paragraph.paragraph_format.space_after = Pt(0)
                paragraph.paragraph_format.line_spacing = 1.0
                paragraph.paragraph_format.alignment = (
                    WD_ALIGN_PARAGRAPH.CENTER if row_index == 0 else WD_ALIGN_PARAGRAPH.LEFT
                )
                for run in paragraph.runs:
                    set_run_font(run, size=font_size, bold=(row_index == 0))

    marker_paragraph._p.addprevious(table._tbl)
    marker_paragraph._element.getparent().remove(marker_paragraph._element)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()

    source = args.source.resolve()
    output = args.output.resolve()
    if not source.is_file():
        raise SystemExit("Markdown source not found: " + str(source))
    if shutil.which("pandoc") is None:
        raise SystemExit("pandoc is required to build DOCX with editable equations")

    source_text = source.read_text(encoding="utf-8")
    prepared_text, pipe_tables = extract_pipe_tables(source_text)
    if not pipe_tables:
        raise SystemExit("No pipe tables found in the Chapter 2 source")
    output.parent.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="vkr-docx-") as tmp:
        reference = Path(tmp) / "reference.docx"
        prepared_source = Path(tmp) / "chapter_02.md"
        make_reference_docx(reference)
        prepared_source.write_text(prepared_text, encoding="utf-8")
        command = [
            "pandoc",
            str(prepared_source),
            "--from=markdown+tex_math_single_backslash+tex_math_dollars+fenced_code_blocks+strikeout+smart",
            "--to=docx",
            "--standalone",
            "--reference-doc=" + str(reference),
            "--metadata", "lang:ru-RU",
            "--output", str(output),
        ]
        subprocess.run(command, check=True)

    doc = Document(output)
    for index, rows in enumerate(pipe_tables):
        marker = "DOCX_PIPE_TABLE_MARKER_" + str(index).zfill(2)
        insert_pipe_table(doc, marker, rows)
    doc.save(output)

    check = Document(output)
    full_text = "\n".join(p.text for p in check.paragraphs)
    if "2.14 Выводы по расчёту" not in full_text:
        raise SystemExit("DOCX validation failed: final section 2.14 is missing")
    if "GEFRAN LT67" not in full_text or "Encoder PMSM" not in full_text:
        raise SystemExit("DOCX validation failed: the accepted two-sensor architecture is missing")
    if len(check.tables) != len(pipe_tables):
        raise SystemExit("DOCX validation failed: expected " + str(len(pipe_tables)) + " populated tables, got " + str(len(check.tables)))
    if not any(t.rows and t.rows[0].cells[0].text.strip() == "Узел / параметр" for t in check.tables):
        raise SystemExit("DOCX validation failed: dimension table was not inserted correctly")
    print("Built " + str(output) + " (" + str(output.stat().st_size) + " bytes, " + str(len(check.tables)) + " populated tables)")


if __name__ == "__main__":
    main()
