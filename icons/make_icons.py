# qkSDF icon generator: SVG sources (32-unit grid) -> sprite sheets 13/20/32 px
import os, subprocess, sys
from PIL import Image

OUT = sys.argv[1]
os.makedirs(OUT + "/svg", exist_ok=True)
A, A2, G, G2, R, Y, D = "#4cc4d8", "#23899b", "#d9d9d9", "#9a9a9a", "#e8574a", "#f2c14e", "#1e1e1e"

GOO = f'''<defs><filter id="goo" x="-20%" y="-20%" width="140%" height="140%">
<feGaussianBlur in="SourceGraphic" stdDeviation="1.6" result="b"/>
<feColorMatrix in="b" mode="matrix" values="1 0 0 0 0  0 1 0 0 0  0 0 1 0 0  0 0 0 22 -9" result="g"/>
<feComposite in="SourceGraphic" in2="g" operator="atop"/></filter>
<radialGradient id="sh" cx="38%" cy="32%" r="70%"><stop offset="0" stop-color="#9ef0ff"/><stop offset="0.55" stop-color="{A}"/><stop offset="1" stop-color="{A2}"/></radialGradient>
<radialGradient id="gr" cx="38%" cy="32%" r="70%"><stop offset="0" stop-color="#ffffff"/><stop offset="0.6" stop-color="{G}"/><stop offset="1" stop-color="{G2}"/></radialGradient>
</defs>'''

def svg(body):
    return f'<svg xmlns="http://www.w3.org/2000/svg" width="32" height="32" viewBox="0 0 32 32">{GOO}{body}</svg>'

def plus(color=A):
    return (f'<circle cx="25" cy="25" r="6.2" fill="{D}"/><circle cx="25" cy="25" r="5.2" fill="{color}"/>'
            f'<rect x="22" y="24.1" width="6" height="1.8" fill="{D}"/><rect x="24.1" y="22" width="1.8" height="6" fill="{D}"/>')

def minus():
    return (f'<circle cx="25" cy="25" r="6.2" fill="{D}"/><circle cx="25" cy="25" r="5.2" fill="{R}"/>'
            f'<rect x="22" y="24.1" width="6" height="1.8" fill="{D}"/>')

def blob(extra="", fill="url(#sh)"):
    return f'<g filter="url(#goo)" fill="{fill}"><circle cx="11.5" cy="17.5" r="7.6"/><circle cx="21.5" cy="13" r="6.4"/>{extra}</g>'

ICONS = [
 ("object",   blob()),
 ("shape",    f'<circle cx="16" cy="16" r="14.2" fill="none" stroke="{A}" stroke-width="1.3" stroke-dasharray="2.2 1.6" opacity="0.75"/>'
              f'<circle cx="16" cy="16" r="11.6" fill="none" stroke="{A}" stroke-width="1.3" stroke-dasharray="2.2 1.6"/>'
              f'<circle cx="16" cy="16" r="9" fill="url(#gr)"/>'),
 ("sphere",   f'<circle cx="13" cy="14" r="10" fill="url(#gr)"/><ellipse cx="13" cy="14" rx="10" ry="3.2" fill="none" stroke="{G2}" stroke-width="0.9"/>' + plus()),
 ("box",      f'<path d="M13 3 L23 8 L23 19 L13 24 L3 19 L3 8 Z" fill="{G2}"/><path d="M13 3 L23 8 L13 13 L3 8 Z" fill="#f4f4f4"/>'
              f'<path d="M3 8 L13 13 L13 24 L3 19 Z" fill="{G}"/>' + plus()),
 ("cylinder", f'<path d="M4 7 L22 7 L22 21 A9 3.4 0 0 1 4 21 Z" fill="url(#gr)"/><ellipse cx="13" cy="7" rx="9" ry="3.4" fill="#f4f4f4" stroke="{G2}" stroke-width="0.8"/>' + plus()),
 ("capsule",  f'<rect x="7" y="2.5" width="12" height="23" rx="6" fill="url(#gr)"/><ellipse cx="13" cy="14" rx="6" ry="1.8" fill="none" stroke="{G2}" stroke-width="0.8"/>' + plus()),
 ("torus",    f'<path fill-rule="evenodd" fill="url(#gr)" d="M2 14 A11 7.5 0 1 0 24 14 A11 7.5 0 1 0 2 14 Z M8 13.2 A5 2.6 0 1 0 18 13.2 A5 2.6 0 1 0 8 13.2 Z"/>' + plus()),
 ("cone",     f'<path d="M13 2.5 L23 21 A10 3.6 0 0 1 3 21 Z" fill="url(#gr)"/><path d="M3 21 A10 3.6 0 0 0 23 21" fill="none" stroke="{G2}" stroke-width="0.8"/>' + plus()),
 ("cut",      f'<mask id="m"><rect width="32" height="32" fill="white"/><circle cx="22.5" cy="11" r="7" fill="black"/></mask>'
              f'<g mask="url(#m)">{blob()}</g><circle cx="22.5" cy="11" r="7" fill="none" stroke="{R}" stroke-width="1.5" stroke-dasharray="2.4 1.6"/>'),
 ("group",    f'<path d="M5 5 L2.5 5 L2.5 27 L5 27" fill="none" stroke="{G}" stroke-width="2"/><path d="M27 5 L29.5 5 L29.5 27 L27 27" fill="none" stroke="{G}" stroke-width="2"/>'
              f'<g transform="translate(16 16) scale(0.72) translate(-16 -16)">{blob()}</g>'),
 ("bake",     f'<mask id="bm"><rect width="32" height="32" fill="black"/><g filter="url(#goo)" fill="white"><circle cx="11.5" cy="17.5" r="7.6"/><circle cx="21.5" cy="13" r="6.4"/></g></mask>'
              f'<clipPath id="c"><rect x="0" y="0" width="16" height="32"/></clipPath><clipPath id="c2"><rect x="16" y="0" width="16" height="32"/></clipPath>'
              f'<g clip-path="url(#c)">{blob()}</g>'
              f'<g clip-path="url(#c2)"><g mask="url(#bm)"><rect x="16" y="0" width="16" height="32" fill="{G}"/>'
              f'<g stroke="{D}" stroke-width="1.1">' + "".join(f'<line x1="{x}" y1="0" x2="{x}" y2="32"/>' for x in (19, 22.5, 26)) +
              "".join(f'<line x1="16" y1="{y}" x2="32" y2="{y}"/>' for y in (8.5, 12, 15.5, 19)) + '</g></g></g>'
              f'<line x1="16" y1="4" x2="16" y2="28" stroke="{Y}" stroke-width="1.2"/>'),
 ("mirror",   f'<g filter="url(#goo)" fill="url(#sh)"><circle cx="9" cy="17" r="6.5"/><circle cx="23" cy="17" r="6.5"/><circle cx="16" cy="12" r="5.5"/></g>'
              f'<line x1="16" y1="1.5" x2="16" y2="30.5" stroke="{Y}" stroke-width="1.6" stroke-dasharray="2.6 1.8"/>'),
 ("mesh",     f'<path d="M13 2.5 L22.5 8 L22.5 19.5 L13 25 L3.5 19.5 L3.5 8 Z" fill="{G2}"/><path d="M13 2.5 L22.5 8 L13 13.5 L3.5 8 Z" fill="#f4f4f4"/><path d="M3.5 8 L13 13.5 L13 25 L3.5 19.5 Z" fill="{G}"/>'
              f'<g stroke="{D}" stroke-width="0.8" fill="none"><path d="M13 13.5 L8 5.3 M13 13.5 L18 5.3 M3.5 8 L8 22 M13 25 L8 16.5 L3.5 13.8 M22.5 8 L17.8 16.8 L13 25 M17.8 16.8 L22.5 14"/></g>' + plus()),
 ("vectron",  blob() + f'<path d="M19 26 L28 26 M24.5 22.5 L28 26 L24.5 29.5" fill="none" stroke="{Y}" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/>'),
 ("array",    f'<g filter="url(#goo)" fill="url(#sh)"><circle cx="6" cy="16" r="4.6"/></g><g fill="url(#sh)" opacity="0.85"><circle cx="16" cy="16" r="4.6"/></g><g fill="url(#sh)" opacity="0.6"><circle cx="26" cy="16" r="4.6"/></g>'
              f'<path d="M3 25.5 L29 25.5 M25.5 22.5 L29 25.5 L25.5 28.5" fill="none" stroke="{Y}" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/>'),
 ("curve",    f'<path d="M5 25 C 5 12, 14 18, 16 12 S 24 5, 27 7" fill="none" stroke="{A2}" stroke-width="7.5" stroke-linecap="round"/>'
              f'<path d="M5 25 C 5 12, 14 18, 16 12 S 24 5, 27 7" fill="none" stroke="url(#sh)" stroke-width="6" stroke-linecap="round"/>'
              f'<path d="M5 25 C 5 12, 14 18, 16 12 S 24 5, 27 7" fill="none" stroke="{Y}" stroke-width="1.1" stroke-dasharray="2 1.6"/>'),
 ("shell",    f'<mask id="sm"><rect width="32" height="32" fill="white"/><circle cx="16" cy="16" r="8.5" fill="black"/><rect x="16" y="0" width="16" height="16" fill="black"/></mask>'
              f'<circle cx="16" cy="16" r="12" fill="url(#sh)" mask="url(#sm)"/><circle cx="16" cy="16" r="8.5" fill="none" stroke="{A2}" stroke-width="0.8"/>'),
 ("live",     f'<clipPath id="lc"><circle cx="11.5" cy="15.5" r="7.6"/><circle cx="20.5" cy="11.5" r="6.4"/><rect x="9" y="12" width="12" height="7"/></clipPath>'
              f'<g filter="url(#goo)" fill="url(#gr)"><circle cx="11.5" cy="15.5" r="7.6"/><circle cx="20.5" cy="11.5" r="6.4"/></g>'
              f'<g clip-path="url(#lc)" stroke="{A2}" stroke-width="0.9" fill="none"><path d="M2 11 L30 11 M2 15.5 L30 15.5 M2 20 L30 20 M7 2 L7 26 M11.5 2 L11.5 26 M16 2 L16 26 M20.5 2 L20.5 26 M25 2 L25 26"/></g>'
              f'<circle cx="24.5" cy="24.5" r="6.6" fill="{D}"/><path d="M20.6 24.5 A3.9 3.9 0 1 1 22 27.5" fill="none" stroke="{Y}" stroke-width="1.7" stroke-linecap="round"/>'
              f'<path d="M18.6 23.2 L20.6 25.6 L22.6 23.2 Z" fill="{Y}"/>')
]

# cut variants of the six primitives: same glyph, red minus badge
for nm in ["sphere", "box", "cylinder", "capsule", "torus", "cone"]:
    body = dict(ICONS)[nm]
    ICONS.append((nm + "_cut", body[:body.rindex('<circle cx="25"')] + minus()))

sizes = [13, 20, 32]
big = {}
for name, body in ICONS:
    p = f"{OUT}/svg/{name}.svg"
    open(p, "w").write(svg(body))
    png = f"/tmp/qksdf_icon_{name}.png"
    subprocess.run(["rsvg-convert", "-w", "256", "-h", "256", p, "-o", png], check=True)
    big[name] = Image.open(png).convert("RGBA")

for s in sizes:
    sheet = Image.new("RGBA", (s * len(ICONS), s), (0, 0, 0, 0))
    for i, (name, _) in enumerate(ICONS):
        im = big[name].resize((s, s), Image.LANCZOS)
        sheet.paste(im, (i * s, 0))
    sheet.save(f"{OUT}/qksdf_icons_{s}.png")

# preview on Modo's dark UI colour, 32 px and 4x enlarged 20 px
prev = Image.new("RGBA", (len(ICONS) * 72 + 16, 190), (48, 48, 48, 255))
for i, (name, _) in enumerate(ICONS):
    prev.alpha_composite(big[name].resize((64, 64), Image.LANCZOS), (8 + i * 72, 8))
    prev.alpha_composite(big[name].resize((32, 32), Image.LANCZOS), (24 + i * 72, 84))
    i20 = big[name].resize((20, 20), Image.LANCZOS)
    prev.alpha_composite(i20, (30 + i * 72, 124))
    i13 = big[name].resize((13, 13), Image.LANCZOS)
    prev.alpha_composite(i13, (33 + i * 72, 158))
prev.save(f"{OUT}/../icons_preview.png")
print("names:", [n for n, _ in ICONS])
