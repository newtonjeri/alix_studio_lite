#!/usr/bin/env python3
"""Builds ALIX_Studio_Lite_Block_Diagrams.drawio, the nine-page block diagram document, as draw.io pages.

    python3 docs/block_diagrams/build_block_diagrams.py            # writes the .drawio beside this file
    bash <agent-kit>/packs/core/skills/drawio-diagram/scripts/export.sh docs/block_diagrams/ALIX_Studio_Lite_Block_Diagrams.drawio

Where it comes from: the document of 3 Dec 2026 (original/ALIX_Studio_Lite_Block_Diagrams_original.pdf). Its boxes and
text are in original_layout.json, read from that PDF's drawing commands (points, top-left origin), so every box stands
where it stood and the theme is the original's (palette, DejaVu Sans, 1.2 pt outlines, the butterfly mark). This script
adds what changed: the corrections checked against Lite's code (CORRECTIONS below, each with its source), and every
connector, drawn again as orthogonal lines through free lanes. Pages 6 and 8 are laid out here from scratch, because
their flows changed.

The build ends with a check of every connector: each segment must be horizontal or vertical and must not pass through
a box that is not its own source, target or container. It prints what it finds and exits 1 on any hit.

Units: the layout is in points (A4 landscape, 841.89 x 595.28). draw.io counts 1/100 inch, so everything is scaled by
100/72 on the way out; the exported PDF is A4 landscape again.
"""
from __future__ import annotations

import base64
import html
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
K = 100.0 / 72.0
PAGE_W, PAGE_H = 841.8898, 595.2756
INK, TEXT, GREY, WHITE, DARK, BLUE = "#1D2430", "#5B6575", "#8A94A6", "#FFFFFF", "#1D2430", "#2F6FE0"
KIND = dict(ui=("#E6EFFF", "#2F6FE0"), srv=("#E3F5F1", "#0F8A72"), hw=("#FFF1E0", "#D9781A"), ext=("#F1E9FF", "#7A4FD0"),
            disk=("#EEF0F3", "#6B7686"), safe=("#FFE8E8", "#D23B3B"), white=(WHITE, GREY))
FONTS = {"F2": ("DejaVu Sans", True), "F3": ("DejaVu Sans", False), "F4": ("DejaVu Sans Condensed", False)}
RED, PURPLE = "#D23B3B", "#7A4FD0"
#: draw.io sets an HTML label 4 of its units (2.88 pt) lower than the same line in the original (measured on page 2:
#: the header title, a box title and a note, each 4 px lower at 100 dpi), so every label is raised by that
RAISE = 2.88

#: What was changed against the original, and where Lite's code says so (branch lite-ui, f0715aa3).
CORRECTIONS = [
    ("2", "E-stop buttons reach both controllers (the original drew a line to the RIGHT one only); the arm workers reach "
          "the controllers through the Ethernet switch the page's own note names", "server/connection.py DEFAULTS, robot_link.py"),
    ("3", "udp_push: the feed is recorded every 20 ms in S2 and every 5 ms only in a lid or seat stream", "server/robot_real.py S2 feed, __init__.py --feed"),
    ("3", "place_correct: the camera's part is switched off", "server/place_correct.py CAMERA_PLACE = False (5 Nov)"),
    ("4", "the pole moves at 100 % when staging, not 50 %", "server/robot_real.py POLE_SPEED_PCT = 100 (27 Oct)"),
    ("4", "the readings go on while a command runs, on a connection of their own", "server/robot_link.py ArmLink.reader (26 Oct)"),
    ("4", "the UDP feed is on only while a run records", "server/udp_push.py, robot_real.py"),
    ("5", "Real Test (Hardware sim, then Real) and Simulation Mode before Real Machine Mode added to the steps", "docs/UI_CONTRACT.md, server/workflow.py run_real"),
    ("6", "the start is a chain of gates in the code's order; rows are not a fixed order; Meet joins the Meet rows; "
          "lid/seat without the camera's correction; feed 20 ms; the run ends where its last row ends", "server/workflow.py run_real, flow.py, mechanism.py"),
    ("7", "E-stop and STOP each lead to Recover (the original chained E-stop into STOP); interlocks: a silent hand or pole, "
          "the simulation gate, and collisions as a confirmation", "server/robot_standin.py, workflow.py run_real"),
    ("8", "the offset gate (10 mm, 10 mm, 1 deg; three attempts) drawn as a decision; the offset only gates and is not "
          "used for the lid and seat plans; safe_to_move is within 3 deg of the travel pose", "server/ugv_link.py, ugv_link_lite.py"),
    ("9", "run feeds are in the day's logs (canfd/); nothing is written to a project's telemetry/", "server/workflow.py run_real, store.py"),
]


def px(v: float) -> str:
    return f"{v * K:.2f}px"


def num(v: float) -> str:
    return f"{v * K:.2f}".rstrip("0").rstrip(".")


def esc(text: str) -> str:
    return html.escape(text, quote=False)


def attr(text: str) -> str:
    return html.escape(text, quote=True)


class Page:
    def __init__(self, n: int, name: str):
        self.n, self.name = n, name
        self.cells: list[str] = []
        self.geo: dict[str, tuple] = {}          # id -> (x, y, w, h) in points, every vertex an edge may meet or cross
        self.solid: set[str] = set()             # ids an edge must not pass through
        self.titles: dict[str, str] = {}         # a box's title -> id
        self.edges: list[dict] = []
        self._k = 0

    def nid(self, hint: str | None = None) -> str:
        self._k += 1
        return f"p{self.n}_{hint or 'c'}{self._k}"

    # ── shapes ────────────────────────────────────────────────────────────────────────────────────────────────────
    def cell(self, cid: str, value: str, style: str, x: float, y: float, w: float, h: float) -> str:
        self.cells.append(f'<mxCell id="{cid}" value="{attr(value)}" style="{style}" vertex="1" parent="1">'
                          f'<mxGeometry x="{num(x)}" y="{num(y)}" width="{num(w)}" height="{num(h)}" as="geometry"/></mxCell>')
        return cid

    def rect(self, x, y, w, h, fill, stroke=None, r=0.0, dash=False, width=1.2, cid=None, solid=False, value=""):
        cid = cid or self.nid("r")
        style = (f"rounded={1 if r else 0};absoluteArcSize=1;arcSize={num(2 * r)};whiteSpace=wrap;html=1;"
                 f"fillColor={fill or 'none'};strokeColor={stroke or 'none'};strokeWidth={num(width)};"
                 + (f"dashed=1;dashPattern={num(4) if False else '4 3'};" if dash else ""))
        self.cell(cid, value, style, x, y, w, h)
        self.geo[cid] = (x, y, w, h)
        if solid:
            self.solid.add(cid)
        return cid

    def image(self, x, y, w, h):
        data = base64.b64encode((HERE / "butterfly.png").read_bytes()).decode()
        self.cell(self.nid("logo"), "", f"shape=image;imageAspect=0;aspect=fixed;image=data:image/png,{data};", x, y, w, h)

    def box(self, x, y, w, h, kind, title, body=(), *, cid=None, ts=9.0, bs=7.6, centre=False, r=6.0, top=14.0, gap=None,
            title_colour=INK, sub=None, dash=False, solid=True, fill=None, stroke=None, bullet=None, width=1.2, sub_family="DejaVu Sans",
            ctop=None, sub_lead=None):
        """A rounded box with a bold title and body lines. ``body``: ("bullet" | "plain", text[, size[, colour]]).
        ``centre``: the title (and ``sub``, a small line under it) centred in the box; ``ctop`` then puts the title's
        baseline that far under the box's top (as ``top`` does for a left box), not in the middle."""
        f, s = KIND[kind]
        f, s = fill if fill is not None else f, stroke if stroke is not None else s
        cid = cid or self.nid("b")
        if centre:
            parts = [f'<div style="font-weight:bold;font-size:{px(ts)};line-height:{px(1.2 * ts)};color:{title_colour};">{t}</div>'
                     for t in ([title] if isinstance(title, str) else title) if t]
            for i, t in enumerate([sub] if isinstance(sub, str) else (sub or [])):
                mt = f"margin-top:{px(gap)};" if gap and not i else ""
                parts.append(f'<div style="font-family:\'{sub_family}\';font-size:{px(bs)};line-height:{px(sub_lead or 1.3 * bs)};'
                             f'color:{TEXT};{mt}">{esc(t)}</div>')
            label = "".join(parts)
            style = "align=center;verticalAlign=middle;spacing=0;" if ctop is None else \
                f"align=center;verticalAlign=top;spacing=0;spacingTop={num(ctop - 0.946 * ts - RAISE)};"
        else:
            parts = []
            if title:
                parts.append(f'<div style="font-weight:bold;font-size:{px(ts)};line-height:{px(1.22 * ts)};color:{title_colour};">{esc(title)}</div>')
            first = True
            for item in body:
                k, t = item[0], item[1]
                size = item[2] if len(item) > 2 and item[2] else bs
                colour = item[3] if len(item) > 3 and item[3] else TEXT
                g = (y1_gap(ts, size) if gap is None else gap) if first and title else 0.0
                mt = f"margin-top:{px(g)};" if g > 0.05 else ""
                base = f"font-family:'DejaVu Sans Condensed';font-size:{px(size)};line-height:{px(1.25 * size)};color:{colour};margin-left:{px(7)};{mt}"
                if k == "bullet":
                    parts.append(f'<div style="{base}text-indent:-{px(6.2)};"><span style="display:inline-block;width:{px(6.2)};'
                                 f'text-indent:0;color:{bullet or s};">&#8226;</span>{esc(t)}</div>')
                else:
                    parts.append(f'<div style="{base}">{esc(t)}</div>')
                first = False
            label = "".join(parts)
            style = (f"align=left;verticalAlign=top;spacing=0;spacingLeft={num(6)};spacingRight={num(4)};"
                     f"spacingTop={num(top - 0.956 * ts - RAISE)};")
        style = (f"rounded=1;absoluteArcSize=1;arcSize={num(2 * r)};whiteSpace=wrap;html=1;fillColor={f};strokeColor={s or 'none'};"
                 f"strokeWidth={num(width)};fontFamily=DejaVu Sans;fontSize={num(ts)};fontColor={INK};" + style
                 + ("dashed=1;dashPattern=4 3;" if dash else ""))
        self.cell(cid, label, style, x, y, w, h)
        self.geo[cid] = (x, y, w, h)
        if solid:
            self.solid.add(cid)
        if title:
            self.titles[title if isinstance(title, str) else " ".join(title)] = cid
        return cid

    def diamond(self, x, y, w, h, lines, *, cid=None, kind="white", ts=7.4):
        f, s = KIND[kind]
        cid = cid or self.nid("d")
        label = "".join(f'<div style="font-weight:bold;font-size:{px(ts)};line-height:{px(1.2 * ts)};color:{INK};">{esc(t)}</div>' for t in lines)
        self.cell(cid, label, f"rhombus;whiteSpace=wrap;html=1;fillColor={f};strokeColor={s};strokeWidth={num(1.2)};"
                              f"fontFamily=DejaVu Sans;fontSize={num(ts)};fontColor={INK};align=center;verticalAlign=middle;spacing=0;", x, y, w, h)
        self.geo[cid] = (x, y, w, h)
        self.solid.add(cid)
        return cid

    def text(self, x, baseline, lines, *, font="F3", size=7.6, colour=TEXT, plate=False, lead=None, width=None, cid=None):
        """Text whose first line's baseline is at ``baseline``; ``lines`` keep their breaks unless ``width`` wraps them."""
        family, bold = FONTS[font]
        lines = [lines] if isinstance(lines, str) else list(lines)
        lh = lead or 1.3 * size
        top = baseline - (lh / 2 + 0.346 * size) - RAISE
        body = "<br>".join(esc(t).replace("  ", "&nbsp; ") for t in lines)
        if plate:
            body = "&nbsp;" + body + "&nbsp;"
        value = f'<div style="line-height:{px(lh)};">{body}</div>'
        w = width or max(len(t) for t in lines) * size * (0.64 if bold else 0.43 if font == "F4" else 0.52) + (6 if plate else 0)
        w = min(w, PAGE_W - 6 - x)                               # the export crops to what is drawn: never past the page
        style = (f"text;html=1;align=left;verticalAlign=top;spacing=0;whiteSpace={'wrap' if width else 'nowrap'};"
                 f"fontFamily={family};fontSize={num(size)};fontColor={colour};fontStyle={1 if bold else 0};"
                 + (f"labelBackgroundColor={WHITE};" if plate else ""))
        return self.cell(cid or self.nid("t"), value, style, x - (2 if plate else 0), top, w, lh * len(lines))

    # ── connectors ────────────────────────────────────────────────────────────────────────────────────────────────
    def edge(self, src, dst, pts, *, label=None, colour=GREY, both=False, dash=False, at=0.0, off=(0.0, 0.0), arrow=True,
             label_colour=TEXT, label_size=6.8, below=None):
        """A connector from box ``src`` to box ``dst`` through ``pts`` (points, absolute): the first on the source's
        outline, the last on the target's, the rest its corners. Every segment must be horizontal or vertical.
        ``below``: lines set under a horizontal line, with ``label`` then set over it, so the line stays whole."""
        a, b = self.titles.get(src, src), self.titles.get(dst, dst)
        label = [label] if isinstance(label, str) else (label or [])
        below = [below] if isinstance(below, str) else (below or [])
        lh = 1.2 * label_size
        if below and off == (0.0, 0.0):
            off = (0.0, -(len(label) * lh / 2 + 1.5))
        (sx, sy, sw, sh), (tx, ty, tw, th) = self.geo[a], self.geo[b]
        (x0, y0), (x1, y1) = pts[0], pts[-1]
        style = (f"edgeStyle=orthogonalEdgeStyle;rounded=0;html=1;strokeColor={colour};strokeWidth={num(1.1)};"
                 f"endArrow={'block' if arrow else 'none'};endFill=1;endSize={num(3.6)};"
                 f"startArrow={'block' if both else 'none'};startFill=1;startSize={num(3.6)};"
                 f"exitX={(x0 - sx) / sw:.4f};exitY={(y0 - sy) / sh:.4f};exitDx=0;exitDy=0;exitPerimeter=0;"
                 f"entryX={(x1 - tx) / tw:.4f};entryY={(y1 - ty) / th:.4f};entryDx=0;entryDy=0;entryPerimeter=0;"
                 f"fontFamily=DejaVu Sans Condensed;fontSize={num(label_size)};fontColor={label_colour};labelBackgroundColor={WHITE};"
                 + ("dashed=1;dashPattern=4 3;" if dash else ""))
        mid = "".join(f'<mxPoint x="{num(x)}" y="{num(y)}"/>' for x, y in pts[1:-1])
        geo = (f'<mxGeometry x="{at:.3f}" y="0" relative="1" as="geometry">'
               + (f'<Array as="points">{mid}</Array>' if mid else "")
               + (f'<mxPoint x="{num(off[0])}" y="{num(off[1])}" as="offset"/>' if off != (0.0, 0.0) else "") + "</mxGeometry>")
        cid = self.nid("e")
        value = "<br>".join(esc(t) for t in label)
        self.cells.append(f'<mxCell id="{cid}" value="{attr(value)}" style="{style}" edge="1" parent="1" source="{a}" target="{b}">{geo}</mxCell>')
        if below:
            under = "<br>".join(esc(t) for t in below)
            self.cells.append(
                f'<mxCell id="{cid}_under" value="{attr(under)}" style="edgeLabel;html=1;align=center;verticalAlign=middle;resizable=0;points=[];'
                f'fontFamily=DejaVu Sans Condensed;fontSize={num(label_size)};fontColor={label_colour};labelBackgroundColor={WHITE};" '
                f'vertex="1" connectable="0" parent="{cid}"><mxGeometry x="{at:.3f}" relative="1" as="geometry">'
                f'<mxPoint x="0" y="{num(len(below) * lh / 2 + 1.5)}" as="offset"/></mxGeometry></mxCell>')
        self.edges.append(dict(id=cid, src=a, dst=b, pts=[tuple(map(float, p)) for p in pts], label=value))
        return cid

    def xml(self) -> str:
        return (f'<diagram id="page{self.n}" name="{attr(self.name)}"><mxGraphModel dx="1200" dy="800" grid="0" gridSize="10" guides="1" '
                f'tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="{round(PAGE_W * K)}" '
                f'pageHeight="{round(PAGE_H * K)}" math="0" shadow="0"><root><mxCell id="0"/><mxCell id="1" parent="0"/>'
                + "".join(self.cells) + "</root></mxGraphModel></diagram>")

    # ── the check ─────────────────────────────────────────────────────────────────────────────────────────────────
    def check(self) -> list[str]:
        found = []
        segs = []
        for e in self.edges:
            own = {e["src"], e["dst"]}
            ends = [self.geo[e["src"]], self.geo[e["dst"]]]
            for (x0, y0), (x1, y1) in zip(e["pts"], e["pts"][1:]):
                if abs(x0 - x1) > 0.01 and abs(y0 - y1) > 0.01:
                    found.append(f"page {self.n}: {e['id']} ({e['label'] or 'no label'}) has a slanted segment {x0:g},{y0:g} to {x1:g},{y1:g}")
                segs.append((e["id"], x0, y0, x1, y1))
                for cid in self.solid - own:
                    bx, by, bw, bh = self.geo[cid]
                    if any(bx <= ex and by <= ey and bx + bw >= ex + ew and by + bh >= ey + eh for ex, ey, ew, eh in ends):
                        continue                                    # a container of the edge's own source or target
                    lo_x, hi_x, lo_y, hi_y = min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1)
                    if lo_x < bx + bw - 0.6 and hi_x > bx + 0.6 and lo_y < by + bh - 0.6 and hi_y > by + 0.6:
                        found.append(f"page {self.n}: {e['id']} ({e['label'] or 'no label'}) passes through {self.title_of(cid)}")
            for (px_, py_), who in ((e["pts"][0], e["src"]), (e["pts"][-1], e["dst"])):
                bx, by, bw, bh = self.geo[who]
                on = (abs(px_ - bx) < 0.6 or abs(px_ - bx - bw) < 0.6 or abs(py_ - by) < 0.6 or abs(py_ - by - bh) < 0.6) \
                    and bx - 0.6 <= px_ <= bx + bw + 0.6 and by - 0.6 <= py_ <= by + bh + 0.6
                if not on:
                    found.append(f"page {self.n}: {e['id']} ({e['label'] or 'no label'}) does not end on the outline of {self.title_of(who)}")
        for i, (ea, ax0, ay0, ax1, ay1) in enumerate(segs):      # connectors crossing each other
            for eb, bx0, by0, bx1, by1 in segs[i + 1:]:
                if ea == eb:
                    continue
                h, v = ((ax0, ay0, ax1, ay1), (bx0, by0, bx1, by1)) if abs(ay0 - ay1) < 0.01 else ((bx0, by0, bx1, by1), (ax0, ay0, ax1, ay1))
                if abs(h[1] - h[3]) > 0.01 or abs(v[0] - v[2]) > 0.01:
                    continue
                if min(h[0], h[2]) + 0.3 < v[0] < max(h[0], h[2]) - 0.3 and min(v[1], v[3]) + 0.3 < h[1] < max(v[1], v[3]) - 0.3:
                    found.append(f"page {self.n}: connectors {ea} and {eb} cross at {v[0]:g},{h[1]:g}")
        return found

    def title_of(self, cid: str) -> str:
        return next((t for t, c in self.titles.items() if c == cid), cid)


def y1_gap(ts: float, bs: float, dy: float | None = None) -> float:
    """The space above a box's first body line so it sits where the original set it (11.1 pt under a 9 pt title)."""
    dy = dy if dy is not None else 1.233 * ts
    return dy - (0.264 * ts + 0.971 * bs)


# ── the original's own boxes and text ───────────────────────────────────────────────────────────────────────────────
LAYOUT = json.loads((HERE / "original_layout.json").read_text())


def chrome(pg: Page, cover: bool = False, sub: dict | None = None) -> None:
    """The page's frame as the original drew it: the dark header band (or the cover's dark page), the mark, the
    header's lines and the footer."""
    src = LAYOUT[pg.n - 1]
    for r in src["rects"]:
        if r["fill"] != WHITE:
            pg.rect(r["x"], r["y"], min(r["w"], PAGE_W), min(r["h"], PAGE_H), r["fill"])
    if not cover:
        pg.rect(0, 46, PAGE_W, PAGE_H - 46, WHITE)                       # the page itself, so the export keeps A4
        pg.image(26, 8, 30, 30)
        for t in src["free"]:
            if t["y"] < 46 or t["y"] > 575:
                pg.text(t["x"], t["y"], (sub or {}).get(t["t"], t["t"]), font=t["f"], size=t["s"], colour=t["c"])


def from_original(pg: Page, *, drop=(), sub=None, after=None, body=None, para=None, skip=(), cover=False) -> None:
    """Every box and line of the original page, with this page's changes: ``drop`` (the old connector labels and any
    line taken out), ``sub`` {line: new line}, ``after`` {line: [lines added under it]}, ``body`` {title: body lines},
    ``para`` {a paragraph's first words: [its new lines]}, ``skip`` (titles of boxes left out)."""
    src = LAYOUT[pg.n - 1]
    sub, after, body, para = sub or {}, after or {}, body or {}, para or {}
    chrome(pg, cover)
    if cover:
        pg.image(751.9, 50, 40, 40)
    boxes = [b for b in src["boxes"]]
    big = [b for b in boxes if b["w"] > 20]

    def holds(a, b):
        return a is not b and a["x"] <= b["x"] and a["y"] <= b["y"] and a["x"] + a["w"] >= b["x"] + b["w"] and a["y"] + a["h"] >= b["y"] + b["h"]

    loose = []                                                # lines that are not a box's label: placed as they stood
    for b in sorted(boxes, key=lambda b: -b["w"] * b["h"]):   # containers first, so what they hold is drawn over them
        fill, stroke = b["fill"], b["stroke"]
        if b["w"] <= 20 and not b["lines"]:                   # a legend's swatch
            pg.rect(b["x"], b["y"], b["w"], b["h"], fill, stroke, r=2.5, width=b["width"])
            continue
        lines = [l for l in b["lines"] if l["t"] not in drop]
        container = any(holds(b, o) for o in big)
        flow = []
        for l in lines:                                       # the label: the title where a title stands, and what follows it closely
            if not flow:
                if l["f"] == "F2" and (not container or 9 <= l["y"] - b["y"] <= 17) and not (cover and False):
                    flow.append(l)
                else:
                    loose.append(l)
            elif l["y"] - flow[-1]["y"] <= 1.6 * max(l["s"], flow[-1]["s"]) + 0.5:
                flow.append(l)
            else:
                loose.append(l)
        dash = bool(b["dash"])
        if dash and not fill:                                 # a dashed frame around other boxes
            pg.rect(b["x"], b["y"], b["w"], b["h"], None, stroke, r=9, dash=True, width=b["width"])
            continue
        if not flow:
            cid = pg.rect(b["x"], b["y"], b["w"], b["h"], fill, stroke, r=9 if container else 6, width=b["width"], solid=not container)
            continue
        titles = [l for l in flow if l["f"] == "F2"]
        rest = [l for l in flow if l["f"] != "F2"]
        centred = titles[0]["x"] - b["x"] > 8.5 or cover     # the cover holds centred tiles only ("~5 Hz" starts 8.2 in)
        title = " ".join(sub.get(l["t"], l["t"]) for l in titles)
        if title in skip:
            continue
        kind = b["kind"] if b["kind"] in KIND else "white"
        if centred:
            small = b["w"] <= 30
            tile = {}
            if cover and rest:                                # a key-fact tile: number and caption on the original's baselines
                ts_, bs_ = titles[0]["s"], rest[0]["s"]
                lead = rest[1]["y"] - rest[0]["y"] if len(rest) > 1 else 1.3 * bs_
                tile = dict(ctop=titles[0]["y"] - b["y"], sub_lead=lead,
                            gap=max(0.0, rest[0]["y"] - titles[-1]["y"] - (0.254 * ts_ + lead / 2 + 0.346 * bs_)))
            pg.box(b["x"], b["y"], b["w"], b["h"], kind, [esc(sub.get(l["t"], l["t"])) for l in titles] if len(titles) > 1 else esc(title),
                   ts=titles[0]["s"], bs=rest[0]["s"] if rest else 7.0, centre=True, sub=[sub.get(l["t"], l["t"]) for l in rest],
                   fill=fill or "none", stroke=stroke or "none", r=4 if small else 6, title_colour=titles[0]["c"], solid=not container,
                   width=b["width"], sub_family=FONTS[rest[0]["f"]][0] if rest else "DejaVu Sans", **tile)
            if cover and rest:                                # the cover's tiles: light captions on the dark page
                pg.cells[-1] = pg.cells[-1].replace(f"color:{TEXT};", f"color:{rest[0]['c']};")
            continue
        if title in body:
            items = list(body[title])
            bs = rest[0]["s"] if rest else 7.6
        else:
            items, bs = [], rest[0]["s"] if rest else 7.6
            for l in rest:
                t = sub.get(l["t"], l["t"])
                if l["bullet"]:
                    items.append(["bullet", t, l["s"], l["c"]])
                elif items and items[-1][0] == "bullet":      # a bullet's second line in the original
                    items[-1][1] += " " + t
                else:
                    items.append(["plain", t, l["s"], l["c"]])
                for extra in after.get(l["t"], ()):
                    items.append(["bullet" if l["bullet"] else "plain", extra, l["s"], l["c"]])
        gap = y1_gap(titles[0]["s"], rest[0]["s"], rest[0]["y"] - titles[-1]["y"]) if rest else None
        pg.box(b["x"], b["y"], b["w"], b["h"], kind, title, items, ts=titles[0]["s"], bs=bs, top=titles[0]["y"] - b["y"], gap=gap,
               fill=fill or "none", stroke=stroke or "none", r=9 if container else 6, solid=not container, title_colour=titles[0]["c"],
               width=b["width"])
    free = [t for t in src["free"] + loose if 46 <= t["y"] <= 575 and t["t"] not in drop] if not cover else \
        [t for t in src["free"] + loose if t["t"] not in drop]
    free.sort(key=lambda t: (round(t["x"]), t["y"]))
    groups: list[list] = []
    for t in free:                                            # lines of one paragraph, kept with their breaks
        g = groups[-1] if groups else None
        if g and abs(g[-1]["x"] - t["x"]) < 0.6 and g[-1]["f"] == t["f"] and g[-1]["s"] == t["s"] and g[-1]["c"] == t["c"] \
                and 1.05 * t["s"] <= t["y"] - g[-1]["y"] <= 1.5 * t["s"] and t["s"] < 12:
            g.append(t)
        else:
            groups.append([t])
    for g in groups:
        first = g[0]
        lines = [sub.get(t["t"], t["t"]) for t in g]
        key = next((k for k in para if first["t"].startswith(k)), None)
        if key is not None:
            lines = list(para[key])
        lead = (g[1]["y"] - g[0]["y"]) if len(g) > 1 else None
        plate = first["f"] == "F2" and first["s"] == 8.0 and first["c"] in (GREY, BLUE, "#0F8A72", "#D9781A") and not cover
        pg.text(first["x"], first["y"], lines, font=first["f"], size=first["s"], colour=first["c"], lead=lead, plate=plate)


# ── the pages ───────────────────────────────────────────────────────────────────────────────────────────────────────
def page1() -> Page:
    pg = Page(1, "Cover")
    from_original(pg, cover=True)
    return pg


def page2() -> Page:
    pg = Page(2, "1 System context")
    from_original(pg, drop={"HTTP + JSON", "uses", "HTTP JSON", ":8780", "USB", "Ethernet · TCP 8080"})
    sw = pg.box(584, 256, 44, 30, "disk", ["Ethernet", "switch"], ts=6.4, bs=6.0, centre=True, sub="TCP 8080", cid="p2_switch", r=4)
    B, S, LW, RW = "Operator's browser · Lite UI", "ALIX Studio Lite server (Python)", "LEFT arm worker", "RIGHT arm worker"
    DISK, LC, RC, ES = "Disk: Resources/Projects · Resources/Logs · library", "LEFT controller", "RIGHT controller", "E-stop buttons"
    pg.edge("Operator", B, [(210, 113), (270, 113)], label="uses")
    pg.edge(B, S, [(415, 144), (415, 168)], both=True, label="HTTP + JSON", off=(27, 0))
    pg.edge("UGV (mobile base)", S, [(210, 214), (270, 214)], both=True, label=["HTTP JSON", ":8780"], off=(0, -10.5))
    pg.edge("IMU Wheeltec N100", S, [(210, 332), (226, 332), (226, 236), (270, 236)], label="USB", at=-0.05)
    pg.edge("Wrist camera RealSense D435", S, [(210, 416), (238, 416), (238, 254), (270, 254)], label="USB", at=-0.2)
    pg.edge(S, DISK, [(270, 272), (260, 272), (260, 406), (270, 406)], both=True)
    pg.edge(S, LW, [(340, 280), (340, 300)], both=True)
    pg.edge(S, RW, [(490, 280), (490, 300)], both=True)
    # the arms' network: an arrowhead at each worker and each controller, none at the switch they pass through
    pg.edge(sw, RW, [(600, 286), (600, 369), (490, 369), (490, 364)])
    pg.edge(sw, LW, [(612, 286), (612, 375), (340, 375), (340, 364)])
    pg.edge(sw, LC, [(606, 256), (606, 142), (640, 142)])
    pg.edge(sw, RC, [(628, 271), (640, 271)])
    pg.edge(ES, RC, [(727, 380), (727, 350)], colour=RED, label="IO3", label_colour=RED)
    pg.edge(ES, LC, [(815, 415), (828, 415), (828, 142), (815, 142)], colour=RED, label="IO3", label_colour=RED)
    return pg


def page3() -> Page:
    pg = Page(3, "2 Software architecture")
    from_original(pg, sub={
        "5 ms feed on UDP": "feed on UDP 8089 / 8090",
        "8089 / 8090": "S2: 20 ms · lid/seat: 5 ms",
        "UGV offset first,": "UGV placement first,",
        "plan shifted by IK": "(camera part off, 5 Nov)",
    })
    L1, L2 = "LAYER 1 · WEB UI  (web/index.html designer page + web/lite/*.js modules)", "LAYER 2"
    ids = [c for c, g in pg.geo.items() if abs(g[2] - 786) < 1]              # the four layers, top to bottom
    ids.sort(key=lambda c: pg.geo[c][1])
    for a, b in zip(ids, ids[1:]):
        ya, yb = pg.geo[a][1] + pg.geo[a][3], pg.geo[b][1]
        pg.edge(a, b, [(421, ya), (421, yb)], both=True)
    return pg


def page4() -> Page:
    pg = Page(4, "3 Hardware of one arm")
    from_original(pg, drop={"TCP :8080", "commands + reads", "UDP 5 ms feed", ":8089 L / :8090 R", "joints", "pole", "end RS485", "IO3"},
                  sub={"moves at 50 % when staging": "moves at 100 % when staging"},
                  para={"Lite reads while idle": [
                      "Lite reads on a connection of its own, so the readings go on while a command runs on the other (since 26 Oct; before that, two callers on one "
                      "connection made replies",
                      "time out in the lab, 14 Oct). Joint enable state is checked every second; Robot & mode can clear joint errors and re-enable joints."]})
    W, C = "Lite arm worker", "RealMan controller"
    pg.edge(W, C, [(210, 125), (300, 125)], both=True, label=["TCP :8080", "commands · readings"], below="(a connection each)")
    pg.edge(C, W, [(300, 195), (210, 195)], label=["UDP feed", "while a run records"], below=":8089 L / :8090 R")
    pg.edge(C, "RM75 arm", [(540, 101), (620, 101)], label="joints")
    pg.edge(C, "Lift pole", [(540, 191), (620, 191)], label="pole")
    pg.edge(C, "Inspire hand (6 channels)", [(540, 228), (580, 228), (580, 288), (620, 288)], label="end RS485", at=0.1)
    pg.edge("E-stop button", C, [(620, 376), (420, 376), (420, 240)], colour=RED, label="IO3", at=-0.35, label_colour=RED)
    return pg


def page5() -> Page:
    pg = Page(5, "4 Operator workflow")
    B = "bullet"
    from_original(pg, drop={"not good on the robot? re-teach or retime the region, then run again"},
                  body={
                      "5. Check": [(B, "3D replay", 7.4), (B, "collision check per 5 ms line", 7.4), (B, "optimise / retime", 7.4),
                                   (B, "Real Test: Hardware sim, then Real", 7.4)],
                      "8. S2 Sequence": [(B, "rows per arm", 7.4), (B, "Meet / Wait-for / lid & seat", 7.4), (B, "SAVE / SAVE AS", 7.4),
                                         (B, "Simulation Mode: 3D + collisions", 7.4)],
                      "9. Run": [(B, "Real Machine Mode, once simulated", 7.4), (B, "tick-box confirmation", 7.4),
                                 (B, "both arms start together", 7.4), (B, "IMU recorded", 7.4)],
                  },
                  para={"Steps 1–8 can all be done": [
                      "Steps 1–8 can all be done in Visual sim or Hardware sim first (nothing moves, or the controller simulates). Only Real moves the pole and the hand. "
                      "Drag teaching needs Real.",
                      "A run on the robot asks for the same run completed in Simulation Mode first, or the operator's word that it runs without. Once a run has been "
                      "released, the UGV can start",
                      "the same sequence by itself (page 8)."]})
    t = pg.titles
    row1 = ["1. Project", "2. Robot & mode", "3. Prepare", "4. Region Teaching", "5. Check"]
    row2 = ["6. Trajectory Viewer", "7. S1 Merge & Upload", "8. S2 Sequence", "9. Run", "10. Review"]
    for a, b in zip(row1, row1[1:]):
        xa = pg.geo[t[a]][0] + 140
        pg.edge(a, b, [(xa, 126), (pg.geo[t[b]][0], 126)])
    pg.edge("5. Check", "6. Trajectory Viewer", [(762, 172), (762, 270)])
    for a, b in zip(row2, row2[1:]):
        pg.edge(a, b, [(pg.geo[t[a]][0], 316), (pg.geo[t[b]][0] + 140, 316)])
    pg.edge("10. Review", "4. Region Teaching", [(40, 316), (27, 316), (27, 64), (599, 64), (599, 80)], colour=RED, dash=True,
            label="not good on the robot? re-teach or retime the region, then run again", at=0.25, label_colour=RED)
    return pg


def page6() -> Page:
    pg = Page(6, "5 One S2 run")
    chrome(pg, sub={"What happens between pressing Start and the arms coming back to rest. Both arms run their own rows in parallel.":
                    "What happens between pressing RUN and the end of the last row. Both arms run their own rows in parallel."})
    B = "bullet"
    # the start: the gates of a run on the robot, in the order workflow.run_real takes them
    g0 = pg.box(40, 60, 92, 40, "ui", "RUN pressed", centre=True, ts=8.2, bs=6.8, sub="Real Machine Mode")
    d1 = pg.diamond(156, 54, 100, 52, ["Robot", "ready?"])
    d2 = pg.diamond(280, 54, 112, 52, ["Simulated", "as it is now?"])
    g3 = pg.box(416, 60, 112, 40, "srv", "Programs and points", centre=True, ts=7.8, bs=6.8, sub="found on both controllers")
    d3 = pg.diamond(552, 54, 92, 52, ["IMU", "found?"])
    g4 = pg.box(668, 60, 132, 40, "ui", "Tick-box confirmation", centre=True, ts=7.8, bs=6.8, sub="area clear · E-stops within reach")
    n1 = pg.box(40, 116, 222, 38, "safe", "Refused: nothing moves", [(B, "it needs Real mode, both arms linked, both E-stops clear, and the hand and the pole answering", 6.9)],
                ts=8.2, top=11.5, gap=0.6)
    n2 = pg.box(280, 116, 136, 38, "ui", "The operator is asked", [(B, "simulate it first, or run it without (the operator's word)", 6.9)], ts=8.2, top=11.5, gap=0.6)
    n3 = pg.box(540, 116, 116, 38, "ui", "The operator is asked", [(B, "connect the IMU, or run without it", 6.9)], ts=8.2, top=11.5, gap=0.6, cid="p6_n3")
    pg.edge(g0, d1, [(132, 80), (156, 80)])
    pg.edge(d1, d2, [(256, 80), (280, 80)], label="YES", off=(0, -6))
    pg.edge(d2, g3, [(392, 80), (416, 80)], label="YES", off=(0, -6))
    pg.edge(g3, d3, [(528, 80), (552, 80)])
    pg.edge(d3, g4, [(644, 80), (668, 80)], label="YES", off=(0, -6))
    pg.edge(d1, n1, [(206, 106), (206, 116)], label="NO", off=(9, 0))
    pg.edge(d2, n2, [(336, 106), (336, 116)], label="NO", off=(9, 0))
    pg.edge(d3, n3, [(598, 106), (598, 116)], label="NO", off=(9, 0))
    pg.edge(n2, g3, [(416, 135), (472, 135), (472, 100)], label="runs without", at=-0.45, off=(0, 7))
    pg.edge(n3, g4, [(656, 135), (712, 135), (712, 100)], label="either way", at=-0.45, off=(0, 7))
    fork = pg.box(40, 164, 760, 22, "srv", "Both arms start together · each runs its own rows top to bottom, as saved · every move at the top bar's speed",
                  centre=True, ts=8.0)
    pg.edge(g4, fork, [(780, 100), (780, 164)])
    rows = [("srv", "Pole row", "move the pole, read back (within 5 mm)"),
            ("srv", "Hand row", "set the 6 channels, read back (within 30 counts)"),
            ("srv", "Program row (slot n, Start %)", "its own pole and hand first; the controller moves to the first point, then plays the stored timing"),
            ("srv", "Global Point row", "MoveJ or MoveL to a saved point"),
            ("ext", "Meet / Wait-for row", "Meet: both arms wait for each other · Wait-for: until the other arm has finished a named row"),
            ("srv", "Wait row", "idle for N seconds")]
    lanes, meet = {}, {}
    for side, x in (("LEFT", 48), ("RIGHT", 428)):
        lanes[side] = pg.rect(x, 198, 360, 212, None, GREY, r=9, dash=True, width=0.9, cid=f"p6_lane_{side}")
        pg.text(x + 14, 201, f"{side} arm rows  (each row is one of these)", font="F2", size=8.0, colour=GREY, plate=True)
        for i, (kind, title, line) in enumerate(rows):
            cid = pg.box(x + 12, 212 + 32.6 * i, 336, 29, kind, title, [(B, line, 7.2)], ts=8.2, top=11.6, gap=0.2, cid=f"p6_{side}_{i}")
            if title.startswith("Meet"):
                meet[side] = cid
    pg.edge(fork, lanes["LEFT"], [(330, 186), (330, 198)])       # right of the lane's title on its border
    pg.edge(fork, lanes["RIGHT"], [(710, 186), (710, 198)])
    ym = 212 + 32.6 * 4 + 14.5
    pg.edge(meet["LEFT"], meet["RIGHT"], [(396, ym), (440, ym)], both=True, colour=PURPLE, label="Meet", off=(0, -7), label_colour=PURPLE)
    task = pg.box(160, 424, 520, 72, "hw", "Lid / seat task row (uses BOTH arms; both arms meet at it)", [
        (B, "the right wrist's D435 looks first, before anything moves: gap check on the native depth frame", 8.2),
        (B, "ALIX's plan as it was made, streamed line by line over CanFD (one line every 5 ms), with ALIX's checks and the plan's re-lifts", 8.2),
        (B, "a check that fails, or cannot judge, stops the task there", 8.2),
        (B, "switched off since 5 Nov: the camera's placement correction and camera-made re-lifts; no UGV placement is reported yet", 8.2)], ts=9.0)
    pg.edge(lanes["LEFT"], task, [(284, 410), (284, 424)], both=True)
    pg.edge(lanes["RIGHT"], task, [(554, 410), (554, 424)], both=True)
    end = pg.box(40, 508, 760, 44, "disk", "End of the run", [
        (B, "saved: the run log, the controllers' feed (every 20 ms, unless switched off) and the IMU recording · each controller's own speed is put back · "
            "the arms stay where the last row left them", 7.4),
        (B, "every step is timed against its range: far outside it, both arms stop · STOP or an E-stop at any time ends the run (an E-stop as INTERRUPTED); "
            "nothing moves again until Recover", 7.4)], ts=8.6, top=12.5, gap=0.6)
    pg.edge(lanes["LEFT"], end, [(104, 410), (104, 508)])
    pg.edge(lanes["RIGHT"], end, [(744, 410), (744, 508)])
    return pg


def page7() -> Page:
    pg = Page(7, "6 Safety chain")
    B = "bullet"
    from_original(pg, body={"Interlocks before any motion": [
        (B, "both E-stops CLEAR and not RECOVERING", 8.6),
        (B, "arm linked, joints enabled, no fault", 8.6),
        (B, "hand and pole answering (a silent one blocks both arms)", 8.6),
        (B, "file taught on this arm, with a known stage", 8.6),
        (B, "S2 on the robot: the same run simulated first, or the operator's word", 8.6),
        (B, "collisions the simulation found: shown, the operator confirms or corrects", 8.6),
        (B, "tick-box confirmation completed by the operator", 8.6),
        (B, "replacing a stored program needs confirmation", 8.6),
        (B, "UGV goal only if a person released the sequence", 8.6)]})
    pg.edge("STOP / STOP BOTH (software)", "RECOVER ALL", [(530, 130), (560, 130)])
    pg.edge("Hardware E-stop", "RECOVER ALL", [(155, 70), (155, 58), (680, 58), (680, 70)], label="latched: nothing moves until Recover")
    return pg


def page8() -> Page:
    pg = Page(8, "7 UGV automatic mode")
    chrome(pg)
    B = "bullet"
    for y, fill, name, colour in ((66, "#F1E9FF", "Operator", PURPLE), (186, "#E3F5F1", "Lite (arm side)", "#0F8A72"), (306, "#F1E9FF", "UGV", PURPLE)):
        pg.rect(40, y, 770, 104, fill, None, r=6)
        pg.text(46, y + 14, name, font="F2", size=9.0, colour=colour)
    kw = dict(ts=9.0, bs=8.0)
    rel = pg.box(60, 90, 150, 70, "white", "Release S2 sequence", [(B, "all run checks pass"), (B, "arms' pose = travel pose")], **kw)
    man = pg.box(60, 210, 150, 70, "white", "Manual mode", [(B, "UGV goals rejected"), (B, "(MANUAL_MODE)")], **kw)
    rdy = pg.box(232, 210, 140, 70, "white", "Released: ready", [(B, "GET /status → ready,"), (B, "safe_to_move = true")], **kw)
    gate = pg.diamond(392, 203, 120, 84, ["Offset within", "±10 mm X and Y,", "±1° yaw?"], ts=7.0)
    run = pg.box(532, 210, 130, 70, "white", "Goal accepted → run", [(B, "same rows, programs, speed"), (B, "the offset only gates: the plans run as made"),
                                                                    (B, "feedback events")], ts=9.0, bs=7.6)
    res = pg.box(682, 210, 118, 70, "white", "Result", [(B, "SUCCEEDED / ABORTED / CANCELED"), (B, "safe_to_move: both arms within 3° of the travel pose")],
                 ts=9.0, bs=7.4)
    drv = pg.box(232, 330, 140, 70, "white", "Drive & stop at fixture", [(B, "POST /goals with the offset"), (B, "of base_link to the target")], **kw)
    poll = pg.box(532, 330, 130, 70, "white", "Poll feedback", [(B, "GET /goals/<id>?since=seq"), (B, "may POST /cancel = STOP")], ts=9.0, bs=7.6)
    on = pg.box(682, 330, 118, 70, "white", "Drive on", [(B, "only if safe_to_move"), (B, "otherwise wait for a person")], ts=9.0, bs=7.6)
    pg.edge(rel, man, [(135, 160), (135, 210)], label="release", off=(0, 3))
    pg.edge(man, rdy, [(210, 245), (232, 245)])
    pg.edge(rdy, drv, [(302, 280), (302, 330)], label="ready", off=(0, -4))
    pg.edge(drv, gate, [(372, 352), (382, 352), (382, 245), (392, 245)], label="goal", at=-0.1)
    pg.edge(gate, run, [(512, 245), (532, 245)], label="YES", off=(0, -6))
    pg.edge(gate, drv, [(452, 287), (452, 378), (372, 378)], label=["NO: rejected,", "approach again", "(3 attempts a visit)"], at=-0.62, off=(38, 0))
    pg.edge(run, poll, [(597, 280), (597, 330)], both=True, label="feedback", off=(0, -4))
    pg.edge(run, res, [(662, 245), (682, 245)])
    pg.edge(res, on, [(741, 280), (741, 330)], label="result", off=(0, -4))
    pg.edge(res, rdy, [(741, 210), (741, 197), (302, 197), (302, 210)], label="the release still holds: ready for the next goal", at=0.0)
    pg.box(40, 432, 770, 92, "safe", "The release ENDS (back to manual) when a person has to step in", [
        (B, "operator ends it · mode leaves Real · Lite stops · the sequence, a Program, a point or the speed was changed", 8.8),
        (B, "STOP (page or UGV cancel) · E-stop · a goal ends with an arm away from the travel pose", 8.8),
        (B, "Rule: nothing restarts by itself. The operator re-releases only when the cell is clear and the arms are parked.", 8.8)], ts=9.0)
    return pg


def page9() -> Page:
    pg = Page(9, "8 Data, files and logs")
    from_original(pg, sub={"telemetry/ - run feeds": "telemetry/ - not written yet (run feeds are in the day's logs, canfd/)"},
                  after={"imu/<time>_<label>/ - raw IMU recording + report per S2 run": [
                      "canfd/ - the controllers' feed of each S2 run on the robot, every 20 ms (unless switched off)"]})
    return pg


def main() -> int:
    pages = [page1(), page2(), page3(), page4(), page5(), page6(), page7(), page8(), page9()]
    out = HERE / "ALIX_Studio_Lite_Block_Diagrams.drawio"
    out.write_text('<mxfile host="app.diagrams.net" agent="build_block_diagrams.py" version="24.0.0">' + "".join(p.xml() for p in pages) + "</mxfile>\n")
    found = [f for p in pages for f in p.check()]
    n = sum(len(p.edges) for p in pages)
    print(f"{out.name}: {len(pages)} pages, {n} connectors")
    for f in found:
        print("  " + f)
    print(f"connector check: {len(found)} problem(s)" if found else f"connector check: all {n} connectors are orthogonal, end on their boxes, pass through no box and cross no other connector")
    return 1 if found else 0


if __name__ == "__main__":
    sys.exit(main())
