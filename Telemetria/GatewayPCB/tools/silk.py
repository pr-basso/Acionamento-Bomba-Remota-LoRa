"""Reposiciona as referências na serigrafia sem cobrir pads, vias, outras serigrafias
nem a borda. Roda na placa já roteada (não mexe no cobre).

Uso (na pasta GatewayPCB, com o Python do KiCad):
  .../python3 tools/silk.py
Referências sem lugar livre ficam ocultas (continuam na camada Fab) e são listadas.
"""
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_pcb  # noqa: E402

MM = pcbnew.FromMM
TXT = 0.8          # altura do texto (mm); 0,8 / 0,15 é o mínimo legível da JLCPCB
THK = 0.15
GAP = 0.15         # folga da serigrafia para pads/serigrafia
EDGE = 0.5

# Legendas fixas: (texto, x, y, altura). Pinos de J1/J3 dentro do corpo do borne,
# entre as linhas do contorno; J4/J5 ao lado dos pinos.
LABELS = [
    ("GATEWAY LoRa/MQTT  v0.1", 55.0, 34.0, 1.2),
    ("+5V", 12.5, 73.45, 0.8), ("GND", 17.58, 73.45, 0.8),
    ("GND", 54.0, 74.0, 0.8), ("DQ", 59.08, 74.0, 0.8), ("3V3", 64.16, 74.0, 0.8),
    ("G", 36.0, 6.5, 0.8), ("3V3", 38.54, 6.5, 0.8), ("SCL", 41.08, 6.5, 0.8),
    ("SDA", 43.62, 6.5, 0.8),
    ("TX", 36.0, 19.0, 0.8), ("RX", 38.54, 19.0, 0.8), ("G", 41.08, 19.0, 0.8),
]


def box(bb, grow=0.0):
    return (pcbnew.ToMM(bb.GetLeft()) - grow, pcbnew.ToMM(bb.GetTop()) - grow,
            pcbnew.ToMM(bb.GetRight()) + grow, pcbnew.ToMM(bb.GetBottom()) + grow)


def hit(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def main():
    board = pcbnew.LoadBoard(gen_pcb.PCB)
    obst = []
    for d in list(board.GetDrawings()):
        if d.GetClass() == "PCB_TEXT" and d.GetLayer() == pcbnew.F_SilkS:
            board.Remove(d)
    for txt, x, y, h in LABELS:
        t = pcbnew.PCB_TEXT(board)
        t.SetText(txt)
        t.SetLayer(pcbnew.F_SilkS)
        t.SetTextSize(pcbnew.VECTOR2I(MM(h), MM(h)))
        t.SetTextThickness(MM(max(THK, h * 0.15)))
        t.SetPosition(pcbnew.VECTOR2I(MM(x), MM(y)))
        board.Add(t)
        obst.append(box(t.GetBoundingBox(), GAP))
    for fp in board.GetFootprints():
        for pad in fp.Pads():
            obst.append(box(pad.GetBoundingBox(), GAP))
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS and g.GetClass() != "PCB_TEXT":
                obst.append(box(g.GetBoundingBox(), GAP))
        fp.Value().SetVisible(False) if fp.Value().GetLayer() == pcbnew.F_SilkS else None
    for t in board.GetTracks():
        if t.GetClass() == "PCB_VIA":
            obst.append(box(t.GetBoundingBox(), 0.05))
    W, H = gen_pcb.W, gen_pcb.H
    hidden = []
    # maiores primeiro: ficam com os melhores lugares
    fps = sorted(board.GetFootprints(), key=lambda f: -f.GetBoundingBox(False).GetArea())
    for fp in fps:
        ref = fp.Reference()
        if ref.GetLayer() != pcbnew.F_SilkS:
            continue
        if ref.GetText().startswith("H"):     # furos de fixação: sem legenda
            ref.SetVisible(False)
            continue
        big = fp.GetBoundingBox(False).GetWidth() > MM(6)
        if not big:
            ref.SetTextSize(pcbnew.VECTOR2I(MM(TXT), MM(TXT)))
            ref.SetTextThickness(MM(THK))
        ref.SetKeepUpright(True)
        cy = fp.GetCourtyard(pcbnew.F_CrtYd).BBox() if fp.GetCourtyard(pcbnew.F_CrtYd).OutlineCount() \
            else fp.GetBoundingBox(False)
        x0, y0, x1, y1 = box(cy)
        cx, cyy = (x0 + x1) / 2, (y0 + y1) / 2
        cands = [(0, cx, cyy)] if big else []   # módulos/conectores: no meio do contorno
        for ang in (0, 90):
            ref.SetTextAngleDegrees(ang - fp.GetOrientationDegrees())
            ref.SetPosition(pcbnew.VECTOR2I(MM(cx), MM(cyy)))
            tb = box(ref.GetBoundingBox())
            hw, hh = (tb[2] - tb[0]) / 2, (tb[3] - tb[1]) / 2
            for far in (0.1, 0.6, 1.2):
                for dx, dy in ((0, -1), (0, 1), (-1, 0), (1, 0)):
                    for slide in (0, 0.6, -0.6, 1.2, -1.2, 1.8, -1.8):
                        px = cx + dx * ((x1 - x0) / 2 + hw + far) + (slide if dy else 0)
                        py = cyy + dy * ((y1 - y0) / 2 + hh + far) + (slide if dx else 0)
                        cands.append((ang, px, py))
        done = False
        for ang, px, py in cands:
            ref.SetTextAngleDegrees(ang - fp.GetOrientationDegrees())
            ref.SetPosition(pcbnew.VECTOR2I(MM(px), MM(py)))
            b = box(ref.GetBoundingBox())
            if b[0] < EDGE or b[1] < EDGE or b[2] > W - EDGE or b[3] > H - EDGE:
                continue
            if any(hit(b, o) for o in obst):
                continue
            obst.append(box(ref.GetBoundingBox(), GAP))
            ref.SetVisible(True)
            done = True
            break
        if not done:
            ref.SetVisible(False)
            hidden.append(ref.GetText())
    board.Save(gen_pcb.PCB)
    print("referências ocultas (sem espaço):", ", ".join(sorted(hidden)) or "nenhuma")


if __name__ == "__main__":
    main()
