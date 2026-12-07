from __future__ import annotations

import argparse
import posixpath
import re
import zipfile
from pathlib import Path, PurePosixPath
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
DOCS = ROOT / "docs"
W = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"
A = "{http://schemas.openxmlformats.org/drawingml/2006/main}"
R = "{http://schemas.openxmlformats.org/officeDocument/2006/relationships}"
REL_NS = "{http://schemas.openxmlformats.org/package/2006/relationships}"


def newest_draft() -> Path:
    candidates = [p for p in DOCS.glob("*.docx") if not p.name.startswith("~$")]
    if not candidates:
        raise SystemExit(f"No .docx drafts found in {DOCS}")
    return max(candidates, key=lambda p: p.stat().st_mtime)


def zip_image_path(target: str) -> str:
    target = target.replace("\\", "/")
    if target.startswith("/"):
        return target.lstrip("/")
    return posixpath.normpath(posixpath.join("word", target))


def markdown_escape(text: str) -> str:
    return re.sub(r"([\\`*_{}\[\]<>])", r"\\\1", text)


def is_heading(block: dict, first_text: bool) -> bool:
    text = block["text"]
    if not text or block["images"]:
        return False
    if re.match(r"Heading\s*\d", block["style"], flags=re.IGNORECASE):
        return True
    if first_text:
        return False
    # This draft uses Normal paragraph styles for headings, so short standalone
    # labels are treated as section headings when Word has no heading style.
    return len(text) <= 80 and not re.search(r"[.!;:]$", text)


def paragraph_blocks(z: zipfile.ZipFile, asset_dir: Path, output_dir: Path) -> list[dict]:
    doc = ET.fromstring(z.read("word/document.xml"))
    rel_root = ET.fromstring(z.read("word/_rels/document.xml.rels"))
    rels = {item.attrib["Id"]: item.attrib["Target"] for item in rel_root.findall(f"{REL_NS}Relationship")}
    body = doc.find(f"{W}body")
    blocks = []
    image_number = 0
    for p in body.findall(f"{W}p") if body is not None else []:
        pieces = []
        text_parts = []
        image_count = 0
        for node in p.iter():
            if node.tag == f"{W}t":
                value = node.text or ""
                pieces.append(markdown_escape(value))
                text_parts.append(value)
            elif node.tag == f"{W}tab":
                pieces.append("    ")
            elif node.tag == f"{W}br":
                pieces.append("  \n")
            elif node.tag == f"{A}blip":
                rid = node.attrib.get(f"{R}embed") or node.attrib.get(f"{R}link")
                if not rid or rid not in rels:
                    continue
                archive_path = zip_image_path(rels[rid])
                image_number += 1
                suffix = PurePosixPath(archive_path).suffix or ".bin"
                filename = f"image-{image_number}{suffix.lower()}"
                asset_dir.mkdir(parents=True, exist_ok=True)
                (asset_dir / filename).write_bytes(z.read(archive_path))
                relative_asset_dir = posixpath.relpath(asset_dir.as_posix(), output_dir.as_posix())
                image_link = posixpath.join(relative_asset_dir, filename)
                image_count += 1
                pieces.append(f"![Included image {image_number}](<{image_link}>)")
        text = "".join(text_parts).strip()
        content = "".join(pieces).strip()
        if text or image_count:
            ppr = p.find(f"{W}pPr")
            style = ""
            if ppr is not None:
                style_node = ppr.find(f"{W}pStyle")
                if style_node is not None:
                    style = style_node.attrib.get(f"{W}val", "")
            blocks.append({"text": text, "content": content, "images": image_count, "style": style})
    return blocks


def render_markdown(blocks: list[dict], fallback_title: str) -> str:
    lines = []
    title_done = False
    first_text = True
    for block in blocks:
        if not title_done and block["text"]:
            lines.extend([f"# {markdown_escape(block['text'])}", ""])
            title_done = True
            first_text = False
            continue
        heading = is_heading(block, first_text)
        if block["text"]:
            first_text = False
        if heading:
            lines.extend([f"## {markdown_escape(block['text'])}", ""])
        elif block["content"]:
            lines.extend([block["content"], ""])
    if not title_done:
        lines.extend([f"# {markdown_escape(fallback_title)}", ""])
    return "\n".join(lines).rstrip() + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description="Extract a DOCX draft into Markdown and local image assets.")
    parser.add_argument("source", nargs="?", type=Path, help="DOCX to convert; defaults to the newest DOCX in docs/")
    parser.add_argument("--output", type=Path, default=DOCS / "popularization-draft.md", help="Markdown output path")
    args = parser.parse_args()
    source = args.source or newest_draft()
    if not source.is_absolute():
        source = ROOT / source
    output = args.output if args.output.is_absolute() else ROOT / args.output
    asset_dir = output.parent / f"{output.stem}-assets"
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(source) as z:
        blocks = paragraph_blocks(z, asset_dir, output.parent)
    title = next((b["text"] for b in blocks if b["text"]), source.stem)
    output.write_text(render_markdown(blocks, title), encoding="utf-8")
    print(f"Built {output} from {source}")
    if asset_dir.exists():
        print(f"Extracted images to {asset_dir}")


if __name__ == "__main__":
    main()
