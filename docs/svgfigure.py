"""A small SVG drawing board for the figures in this folder.

Every figure comes in two files, one for GitHub's light theme and one for the dark one. The files load nothing:
the letters a figure uses are cut from Archivo (SIL Open Font License, see fonts/OFL.txt) and stored inside it.
"""

import base64
import io
from contextlib import contextmanager
from html import escape
from pathlib import Path

from fontTools import subset
from fontTools.ttLib import TTFont

HERE = Path(__file__).resolve().parent

# Ink and greys follow GitHub's own page. Each project adds one accent colour.
THEMES = {
    "light": dict(paper="#ffffff", ink="#1f2328", text="#59636e", grey="#8c959f", hair="#d1d9e0", wash="#eef1f4"),
    "dark": dict(paper="#0d1117", ink="#e6edf3", text="#9198a1", grey="#6e7681", hair="#30363d", wash="#1b2129"),
}
FONTS = {"regular": ("Archivo-Regular.ttf", 400, "normal"), "bold": ("Archivo-SemiBold.ttf", 600, "normal"),
         "italic": ("Archivo-Italic.ttf", 400, "italic")}
FALLBACK = '-apple-system,"Segoe UI",Helvetica,Arial,sans-serif'
METRICS = {style: TTFont(HERE / "fonts" / file) for style, (file, _, _) in FONTS.items()}


def text_width(s, size=14, style="regular"):
    font = METRICS[style]
    names, widths = font.getBestCmap(), font["hmtx"]
    return sum(widths[names[ord(c)]][0] for c in s) * size / font["head"].unitsPerEm


class Figure:
    def __init__(self, theme, width, height, title, accent):
        self.theme, self.width, self.height, self.title = theme, width, height, title
        self.colors = {**THEMES[theme], **accent[theme]}
        self.marks, self.css = [], []
        self.letters = {style: set() for style in FONTS}

    def color(self, name):
        return self.colors.get(name, name)

    def style(self, stroke=None, width=1.25, fill="none", dash=None, opacity=None, cls=None):
        out = f' fill="{self.color(fill)}"'
        if stroke:
            out += f' stroke="{self.color(stroke)}" stroke-width="{width:g}" stroke-linecap="round" stroke-linejoin="round"'
        if dash:
            out += f' stroke-dasharray="{dash}"'
        if opacity is not None:
            out += f' opacity="{opacity:g}"'
        if cls:
            out += f' class="{cls}"'
        return out

    def path(self, d, **style):
        self.marks.append(f'<path d="{d}"{self.style(**style)}/>')

    def line(self, x1, y1, x2, y2, stroke="ink", **style):
        self.path(f"M{x1:.2f} {y1:.2f}L{x2:.2f} {y2:.2f}", stroke=stroke, **style)

    def lines(self, points, close=False, **style):
        self.path("M" + "L".join(f"{x:.2f} {y:.2f}" for x, y in points) + ("Z" if close else ""), **style)

    def rect(self, x, y, w, h, r=0, **style):
        self.marks.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" rx="{r:g}"{self.style(**style)}/>')

    def circle(self, x, y, r, **style):
        self.marks.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:g}"{self.style(**style)}/>')

    def arrow(self, points, stroke="ink", width=1.25, head=6.5, **style):
        """A line with an open arrowhead at its end."""
        self.lines(points, stroke=stroke, width=width, **style)
        (x0, y0), (x1, y1) = points[-2:]
        length = ((x1 - x0) ** 2 + (y1 - y0) ** 2) ** .5
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        wing = head * .5
        self.lines([(x1 - head * ux + wing * uy, y1 - head * uy - wing * ux), (x1, y1),
                    (x1 - head * ux - wing * uy, y1 - head * uy + wing * ux)], stroke=stroke, width=width)

    def text(self, x, y, s, size=14, style="regular", fill="text", anchor="start", leading=1.42, halo=False, turn=0):
        """One line, or a list of lines."""
        for i, line in enumerate([s] if isinstance(s, str) else s):
            self.letters[style].update(line)
            at = f'x="{x:.2f}" y="{y + i * size * leading:.2f}"'
            spin = f' transform="rotate({turn:g} {x:.2f} {y:.2f})"' if turn else ""
            edge = (f' stroke="{self.color("paper")}" stroke-width="4" stroke-linejoin="round" paint-order="stroke"'
                    if halo else "")
            self.marks.append(f'<text {at} class="{style}" font-size="{size:g}" text-anchor="{anchor}" '
                              f'fill="{self.color(fill)}"{edge}{spin}>{escape(line)}</text>')

    def image(self, x, y, w, h, file, clip=None):
        data = base64.b64encode(Path(file).read_bytes()).decode()
        self.marks.append(f'<image x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" '
                          f'preserveAspectRatio="xMidYMid slice" href="data:image/jpeg;base64,{data}"/>')

    @contextmanager
    def group(self, x=0, y=0, turn=0, scale=1, cls=None, opacity=None):
        extra = (f' class="{cls}"' if cls else "") + (f' opacity="{opacity:g}"' if opacity is not None else "")
        self.marks.append(f'<g transform="translate({x:.2f} {y:.2f}) rotate({turn:.2f}) scale({scale:g})"{extra}>')
        yield
        self.marks.append("</g>")

    def font_faces(self):
        for style, letters in self.letters.items():
            if not letters:
                continue
            file, weight, slant = FONTS[style]
            font = TTFont(HERE / "fonts" / file, recalcTimestamp=False)
            cut = subset.Subsetter(subset.Options(layout_features=["kern"], notdef_outline=True))
            cut.populate(text="".join(letters))
            cut.subset(font)
            font.flavor = "woff"
            data = io.BytesIO()
            font.save(data)
            yield (f'@font-face{{font-family:"{style}";src:url(data:font/woff;base64,'
                   f'{base64.b64encode(data.getvalue()).decode()}) format("woff");font-weight:{weight};font-style:{slant}}}'
                   f'.{style}{{font-family:"{style}",{FALLBACK};font-weight:{weight};font-style:{slant}}}')

    def save(self, name):
        path = HERE / f"{name}-{self.theme}.svg"
        path.write_text(
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {self.width} {self.height}" '
            f'width="{self.width}" height="{self.height}" role="img">\n<title>{escape(self.title)}</title>\n'
            f'<style>{"".join(self.font_faces())}{"".join(self.css)}</style>\n' + "\n".join(self.marks) + "\n</svg>\n",
            encoding="utf-8")
        print(f"{path.name}  {path.stat().st_size / 1024:.0f} KB")
