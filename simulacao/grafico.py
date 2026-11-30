# Gera resultados/failsafe.svg (largura do pulso do ESC 1 x tempo) a partir dos CSVs de rodar.sh.
# Uso: python3 grafico.py resultados/codigo_base.csv resultados/codigo_modificado.csv
import csv, sys

def serie(path):
    pts, last = [], None
    for r in csv.DictReader(open(path)):
        t, v = float(r["t_s"]), int(r["esc1_us"])
        if 15 <= t <= 45 and v != last:
            pts.append((t, v)); last = v
    return pts

W, H, L, R, T, B = 760, 340, 70, 20, 40, 50
X = lambda t: L + (t - 15) / 30 * (W - L - R)
Y = lambda v: T + (2050 - v) / 1100 * (H - T - B)

def degraus(pts):
    d, prev = [], None
    for t, v in pts:
        if prev is not None: d.append(f"L{X(t):.1f},{Y(prev):.1f}")
        d.append(("M" if prev is None else "L") + f"{X(t):.1f},{Y(v):.1f}"); prev = v
    d.append(f"L{X(45):.1f},{Y(prev):.1f}")
    return "".join(d)

base, mod = serie(sys.argv[1]), serie(sys.argv[2])
s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" font-family="sans-serif" font-size="12">',
     f'<rect width="{W}" height="{H}" fill="#fff"/>',
     f'<rect x="{X(25):.1f}" y="{T}" width="{X(40)-X(25):.1f}" height="{H-T-B}" fill="#f0f0f0"/>',
     f'<text x="{X(32.5):.1f}" y="{T+30}" text-anchor="middle" fill="#555">rádio sem sinal</text>',
     f'<text x="{L}" y="22" font-size="14" font-weight="bold" fill="#222">Perda de sinal do rádio aos 25 s: código base x modificado</text>']
for v in range(1000, 2001, 200):
    s.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="#e3e3e3"/>'
             f'<text x="{L-8}" y="{Y(v)+4:.1f}" text-anchor="end" fill="#444">{v}</text>')
for t in range(15, 46, 5):
    s.append(f'<text x="{X(t):.1f}" y="{H-B+18}" text-anchor="middle" fill="#444">{t}</text>')
s += [f'<text x="{(L+W-R)/2:.1f}" y="{H-12}" text-anchor="middle" fill="#444">tempo simulado (s)</text>',
      f'<text transform="translate(18,{(T+H-B)/2:.1f}) rotate(-90)" text-anchor="middle" fill="#444">pulso do ESC 1 (µs)</text>',
      f'<path d="{degraus(base)}" fill="none" stroke="#8a8f98" stroke-width="2.5"/>',
      f'<path d="{degraus(mod)}" fill="none" stroke="#2a6fdb" stroke-width="2.5"/>',
      f'<line x1="{L+10}" x2="{L+34}" y1="{T+14}" y2="{T+14}" stroke="#8a8f98" stroke-width="2.5"/><text x="{L+40}" y="{T+18}" fill="#333">código base</text>',
      f'<line x1="{L+10}" x2="{L+34}" y1="{T+32}" y2="{T+32}" stroke="#2a6fdb" stroke-width="2.5"/><text x="{L+40}" y="{T+36}" fill="#333">código modificado (failsafe)</text>',
      f'<text x="{X(26):.1f}" y="{Y(1659)-8:.1f}" fill="#555">base: mantém 1659 µs até o rádio voltar</text>',
      f'<text x="{X(26):.1f}" y="{Y(1348)-8:.1f}" fill="#2a6fdb">failsafe: nivela e desce (1348 µs)</text>',
      f'<text x="{X(35.6):.1f}" y="{Y(1000)-8:.1f}" fill="#2a6fdb">motores desligados após 10 s</text>',
      '</svg>']
open("resultados/failsafe.svg", "w").write("\n".join(s) + "\n")
