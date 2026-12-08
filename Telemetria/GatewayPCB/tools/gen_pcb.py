"""Gera gateway.kicad_pcb a partir da netlist do esquema (KiCad 10, Python do KiCad).

Uso (rodar na pasta GatewayPCB):
  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3 tools/gen_pcb.py [--dump]

Monta a placa de 4 camadas, posiciona os componentes (tabela PLACE), desenha o
contorno, as zonas de GND/alimentação e as áreas proibidas. O roteamento é feito
depois pelo Freerouting (tools/route.sh).

ATENÇÃO: sobrescreve gateway.kicad_pcb (trilhas incluídas). Depois de editar a
placa à mão no KiCad, não rode mais este script.
"""
import json
import os
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from sexp import parse, find, first  # noqa: E402

KICAD_CLI = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
FP_ROOT = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints"
PCB = os.path.join(PRJ, "gateway.kicad_pcb")
NETLIST = os.path.join(PRJ, "tools", ".netlist.net")

MM = pcbnew.FromMM


def P(x, y):
    return pcbnew.VECTOR2I(MM(x), MM(y))


# ---------------------------------------------------------------------------
# Netlist
# ---------------------------------------------------------------------------
def read_netlist():
    subprocess.run([KICAD_CLI, "sch", "export", "netlist", "--format", "kicadsexpr",
                    "-o", NETLIST, os.path.join(PRJ, "gateway.kicad_sch")],
                   check=True, capture_output=True)
    n = parse(open(NETLIST, encoding="utf-8").read())
    comps = {}
    for c in find(first(n, "components"), "comp"):
        ref = first(c, "ref")[1]
        fields = {}
        for f in find(first(c, "fields") or [], "field"):
            name = first(f, "name")[1]
            if name not in ("Footprint", "Datasheet"):
                fields[name] = f[2] if len(f) > 2 else ""
        comps[ref] = dict(value=first(c, "value")[1], fp=first(c, "footprint")[1],
                          uuid=first(c, "tstamps")[1], fields=fields)
    pads = {}  # (ref, pin) -> net
    for x in find(first(n, "nets"), "net"):
        name = first(x, "name")[1]
        for y in find(x, "node"):
            pads[(first(y, "ref")[1], first(y, "pin")[1])] = name
    return comps, pads


def load_fp(fpid):
    lib, name = fpid.split(":")
    d = os.path.join(PRJ, "lib", "gateway.pretty") if lib == "gateway" \
        else os.path.join(FP_ROOT, lib + ".pretty")
    fp = pcbnew.FootprintLoad(d, name)
    if fp is None:
        raise SystemExit("footprint não encontrado: " + fpid)
    fp.SetFPID(pcbnew.LIB_ID(lib, name))
    return fp


# Classes de rede (gravadas no gateway.kicad_pro): largura, isolação, via (diâm./furo)
NETCLASSES = {
    "Default": dict(track=0.2, clr=0.18, via=(0.6, 0.3), nets=[]),
    # 0,5 mm ainda entra nos pinos de 0,65 mm do U6 com 0,25 mm de folga
    "PWR": dict(track=0.5, clr=0.2, via=(0.8, 0.4),
                nets=["/VIN", "/VIN_F", "/VIN_P", "+5V", "/VBUS", "/SW"]),
    # +3V3 em trilha no In2 (depois coberto pelo preenchimento); GND desce ao plano In1
    "PLANO": dict(track=0.3, clr=0.2, via=(0.6, 0.3), nets=["GND", "+3V3"]),
    # AVDD do W5500: pinos de 0,5 mm vizinhos, ~100 mA
    "ANALOG": dict(track=0.25, clr=0.18, via=(0.6, 0.3), nets=["/+3V3A"]),
    "USB": dict(track=0.25, clr=0.2, via=(0.6, 0.3), nets=["/USB_DP", "/USB_DN"]),
    "ETH": dict(track=0.25, clr=0.2, via=(0.6, 0.3),
                nets=["/ETH_TXP", "/ETH_TXN", "/ETH_RXP", "/ETH_RXN", "/ETH_RDP", "/ETH_RDN"]),
}


def write_netclasses():
    pro = os.path.join(PRJ, "gateway.kicad_pro")
    d = json.load(open(pro, encoding="utf-8"))
    ns = d.setdefault("net_settings", {})
    base = dict(ns.get("classes", [{}])[0])
    classes, patterns = [], []
    for i, (name, c) in enumerate(NETCLASSES.items()):
        k = dict(base)
        k.update(name=name, track_width=c["track"], clearance=c["clr"],
                 via_diameter=c["via"][0], via_drill=c["via"][1],
                 priority=2147483647 if name == "Default" else i)
        classes.append(k)
        patterns += [{"netclass": name, "pattern": n} for n in c["nets"]]
    ns["classes"] = classes
    ns["netclass_patterns"] = patterns
    ns.pop("netclass_assignments", None)
    rules = d.setdefault("board", {}).setdefault("design_settings", {}).setdefault("rules", {})
    rules.update(min_clearance=0.15, min_track_width=0.15, min_via_diameter=0.5,
                 min_through_hole_diameter=0.2, min_copper_edge_clearance=0.4,
                 min_hole_clearance=0.25, min_via_annular_width=0.13)
    json.dump(d, open(pro, "w", encoding="utf-8"), indent=2)


def build(place):
    write_netclasses()
    comps, pads = read_netlist()
    # placa vazia ligada ao projeto (para herdar classes de rede do .kicad_pro)
    with open(PCB, "w") as f:
        f.write("(kicad_pcb (version 20260206) (generator \"gen_pcb\") (generator_version \"10.0\"))\n")
    board = pcbnew.LoadBoard(PCB)
    board.SetCopperLayerCount(4)
    # In1 = plano GND: tipo "power" faz o Freerouting só passar vias por ele
    board.SetLayerType(pcbnew.In1_Cu, pcbnew.LT_POWER)
    nets = {}

    def net(name):
        if name not in nets:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]

    fps = {}
    for ref, c in sorted(comps.items()):
        fp = load_fp(c["fp"])
        fp.SetReference(ref)
        fp.SetValue(c["value"])
        fp.SetPath(pcbnew.KIID_PATH("/" + c["uuid"]))
        fp.SetSheetname("/")
        fp.SetSheetfile("gateway.kicad_sch")
        board.Add(fp)
        apply_netlist(fp, ref, c, pads, net)
        x, y, rot, side = place.get(ref, (0, 0, 0, "F"))
        if side == "B":
            fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(P(x, y))
        fps[ref] = fp
    # eFuse e ESP32 (calor) e USB-C (pads GND pequenos): ligação sólida ao preenchimento
    for ref in ("U1", "U6", "J2"):
        fps[ref].SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)
    return board, fps, nets


# pinos do símbolo com número diferente do pad do footprint
PIN_ALIAS = {("J2", "SH"): "S1"}


def apply_netlist(fp, ref, c, pads, net):
    """Campos (LCSC) e redes do esquema no footprint; usado também em sync_netlist()."""
    for k, v in c["fields"].items():
        fp.SetField(k, v)
        fp.GetField(k).SetVisible(False)
    for pad in fp.Pads():
        num = pad.GetNumber()
        if (ref, num) in PIN_ALIAS:       # renomeia o pad para casar com o símbolo
            num = PIN_ALIAS[(ref, num)]
            pad.SetNumber(num)
        n = pads.get((ref, num))
        if n:
            pad.SetNet(net(n))


def sync_netlist(path):
    """Atualiza campos e redes de uma placa já roteada sem refazer o roteamento."""
    comps, pads = read_netlist()
    board = pcbnew.LoadBoard(path)

    def net(name):
        ni = board.FindNet(name)
        if ni is None or ni.GetNetCode() <= 0:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
        return ni
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        apply_netlist(fp, ref, comps[ref], pads, net)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(path)


def dump(fps, refs):
    for ref in refs:
        fp = fps[ref]
        print("==", ref, fp.GetFPID().GetLibItemName())
        for pad in sorted(fp.Pads(), key=lambda p: (p.GetNumber())):
            pos = pad.GetPosition()
            print("  %4s %-14s (%6.2f, %6.2f) %s" % (pad.GetNumber(), pad.GetNetname()[:14],
                  pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), pad.GetAttribute()))


# ---------------------------------------------------------------------------
# Placa e posicionamento (mm, origem no canto superior esquerdo, y para baixo)
# Conectores externos (J1 5 V, J2 USB-C, J3 DS18B20, J6 RJ45) na borda de baixo.
# ---------------------------------------------------------------------------
W, H = 87.0, 73.0
HOLES = {"H1": (3.5, 3.5), "H2": (43.0, 3.5), "H3": (3.5, 69.5), "H4": (50.0, 34.5)}

PLACE = {
    # --- LoRa E22 (canto superior esquerdo, pinos de sinal virados para o ESP32)
    "U3": (19.0, 21.2, 180, "F"),
    "C11": (26.0, 45.3, 90, "F"), "C12": (4.0, 33.0, 90, "F"), "C13": (4.0, 36.5, 90, "F"),
    "R11": (42.0, 16.5, 90, "F"), "R12": (4.0, 23.7, 90, "F"), "R13": (4.0, 27.3, 90, "F"),
    # --- ESP32-S3 (antena na borda de cima, à direita)
    "U1": (71.0, 12.75, 0, "F"),
    "C8": (58.5, 9.5, 90, "F"), "C9": (60.0, 13.0, 90, "F"),
    "R4": (58.0, 16.5, 90, "F"), "C10": (60.0, 17.0, 90, "F"),
    "SW1": (52.0, 11.0, 0, "F"), "SW2": (52.0, 19.0, 0, "F"), "R5": (58.0, 21.5, 90, "F"),
    # --- Periféricos (meio, em cima)
    "J4": (34.0, 9.0, 90, "F"), "J5": (34.0, 16.5, 90, "F"),
    "R9": (36.0, 12.7, 0, "F"), "R10": (40.0, 12.7, 0, "F"),
    "D4": (36.0, 22.0, 0, "F"), "R6": (40.0, 22.0, 0, "F"),
    "D5": (36.0, 25.0, 0, "F"), "R7": (40.0, 25.0, 0, "F"),
    "D3": (36.0, 28.0, 0, "F"), "R3": (40.0, 28.0, 0, "F"),
    # --- Entrada 5 V protegida (embaixo à esquerda)
    "J1": (12.5, 67.0, 0, "F"),
    "F1": (8.0, 58.3, 0, "F"), "Q1": (14.0, 58.3, 0, "F"),
    "R27": (14.0, 54.6, 0, "F"), "D6": (19.0, 54.6, 0, "F"),
    "D1": (20.5, 58.6, 0, "F"),
    "C28": (25.8, 58.8, 90, "F"), "C29": (27.8, 58.8, 90, "F"),
    "U6": (30.6, 57.6, 0, "F"), "R28": (30.6, 54.0, 0, "F"), "D7": (25.4, 54.0, 0, "F"),
    "R29": (33.6, 57.6, 90, "F"), "R30": (33.6, 53.9, 90, "F"),
    "C1": (8.0, 45.0, 0, "F"), "C2": (17.0, 47.0, 90, "F"),
    # --- Buck 3,3 V
    "U2": (40.0, 50.0, 0, "F"),
    "C3": (36.5, 50.0, 90, "F"), "C4": (36.5, 53.5, 90, "F"), "C5": (43.5, 47.0, 0, "F"),
    "L1": (45.5, 50.5, 0, "F"), "C6": (49.0, 49.0, 90, "F"), "C7": (49.0, 52.5, 90, "F"),
    "R31": (40.0, 46.3, 0, "F"), "R32": (40.0, 53.7, 0, "F"), "C30": (36.0, 46.3, 0, "F"),
    # --- USB-C
    "J2": (41.0, 68.85, 0, "F"), "U4": (41.0, 60.0, 0, "F"),
    "R1": (36.5, 60.5, 90, "F"), "R2": (45.5, 60.5, 90, "F"), "D2": (32.5, 65.0, 90, "F"),
    # --- DS18B20
    "J3": (51.0, 67.5, 0, "F"), "R8": (55.0, 61.0, 0, "F"),
    # --- Ethernet
    "U5": (74.0, 40.0, 90, "F"), "J6": (70.5, 55.0, 0, "F"),
    "Y1": (72.5, 30.5, 180, "F"), "R14": (69.0, 33.5, 90, "F"), "R15": (76.5, 32.0, 90, "F"),
    "C20": (76.6, 28.5, 0, "F"), "C21": (69.0, 29.5, 90, "F"),
    "R17": (66.5, 37.0, 90, "F"), "R18": (64.5, 37.0, 90, "F"), "R19": (62.5, 37.0, 90, "F"),
    "C19": (67.0, 42.0, 90, "F"),
    "C22": (81.5, 37.0, 90, "F"), "C23": (81.5, 40.5, 90, "F"),
    "FB1": (83.5, 45.5, 90, "F"), "C14": (81.5, 44.0, 90, "F"), "C15": (79.5, 47.5, 0, "F"),
    "C16": (76.0, 47.5, 90, "F"), "C17": (61.0, 52.5, 90, "F"), "C18": (59.0, 52.5, 90, "F"),
    "R16": (74.5, 47.5, 90, "F"),
    "R20": (68.0, 47.5, 90, "F"), "R21": (70.0, 47.5, 90, "F"), "R22": (66.0, 47.5, 90, "F"),
    "C24": (63.0, 48.5, 90, "F"), "C25": (57.0, 48.5, 90, "F"), "C26": (63.0, 52.5, 90, "F"),
    "R23": (72.0, 47.5, 90, "F"), "R24": (59.0, 48.5, 90, "F"), "C27": (61.0, 48.5, 90, "F"),
    "R25": (80.0, 33.0, 90, "F"), "R26": (82.0, 33.0, 90, "F"),
}
for _h, (_x, _y) in HOLES.items():
    PLACE[_h] = (_x, _y, 0, "F")


def outline(board, r=2.0):
    """Contorno retangular com cantos arredondados (raio r)."""
    def seg(a, b):
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(P(*a)); s.SetEnd(P(*b))
        s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.1)); board.Add(s)

    def arc(c, start, mid, end):
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_ARC)
        s.SetArcGeometry(P(*start), P(*mid), P(*end))
        s.SetLayer(pcbnew.Edge_Cuts); s.SetWidth(MM(0.1)); board.Add(s)
    k = r * (1 - 0.7071067811865476)
    seg((r, 0), (W - r, 0)); seg((W, r), (W, H - r))
    seg((W - r, H), (r, H)); seg((0, H - r), (0, r))
    arc(None, (W - r, 0), (W - k, k), (W, r))
    arc(None, (W, H - r), (W - k, H - k), (W - r, H))
    arc(None, (r, H), (k, H - k), (0, H - r))
    arc(None, (0, r), (k, k), (r, 0))


def set_outline(z, pts):
    sps = pcbnew.SHAPE_POLY_SET()
    sps.NewOutline()
    for x, y in pts:
        sps.Append(MM(x), MM(y))
    z.SetOutline(sps)
    sps.this.disown()  # o ZONE passa a ser dono do contorno (senão: double free)


def zone(board, net, layer, pts, priority=0, name=""):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    set_outline(z, pts)
    z.SetAssignedPriority(priority)
    z.SetLocalClearance(MM(0.3))
    z.SetMinThickness(MM(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(MM(0.3))
    z.SetThermalReliefSpokeWidth(MM(0.4))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    if name:
        z.SetZoneName(name)
    board.Add(z)
    return z


def keepout(board, layers, pts, tracks=True, vias=True, fill=False, name=""):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    set_outline(z, pts)
    z.SetDoNotAllowTracks(tracks)
    z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowZoneFills(not fill)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    if name:
        z.SetZoneName(name)
    board.Add(z)


def rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


# Divisão do In2.Cu: +5V à esquerda/embaixo (E22, entrada, buck), +3V3 no resto


# Preenchimentos refeitos depois do roteamento (o Freerouting os veria como planos
# e passaria sinal por cima): GND no F.Cu/B.Cu e +3V3 no espaço livre do In2.
POURS = [("GND", pcbnew.F_Cu, "GND_F"), ("GND", pcbnew.B_Cu, "GND_B"),
         ("+3V3", pcbnew.In2_Cu, "3V3_In2")]


def add_pours(board):
    for net, layer, name in POURS:
        zone(board, board.FindNet(net), layer, rect(0, 0, W, H), 0, name)


def planes(board, nets, pours=True):
    # In1 = GND inteiro, só vias. In2 = sinais e +5V/+3V3 em trilhas, depois +3V3 preenchido.
    zone(board, nets["GND"], pcbnew.In1_Cu, rect(0, 0, W, H), 1, "GND_In1")
    if pours:
        add_pours(board)


def keepouts(board, fps):
    # E22: sem trilhas nem vias sob o módulo no F.Cu (manual Ebyte); o GND do F.Cu passa
    c = fps["U3"].GetPosition()
    cx, cy = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
    keepout(board, [pcbnew.F_Cu], rect(cx - 10.6, cy - 17.8, cx + 10.6, cy + 16.8),
            fill=True, name="E22_sem_trilhas")
    # Antena do ESP32: sem cobre em nenhuma camada (o keepout do footprint não vai p/ o DSN)
    c = fps["U1"].GetPosition()
    cx, cy = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
    keepout(board, [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu],
            rect(max(0, cx - 24), 0, min(W, cx + 24), cy - 6.75), name="antena_ESP32")


def gnd_fanout(board, fps):
    """Uma via de GND travada junto de cada pad GND SMD (o Freerouting não desce
    bem os pinos finos até o plano In1). Procura posição livre fora dos pads."""
    gnd = board.FindNet("GND")
    VR, CL, TW = 0.3, 0.2, 0.3            # raio da via, folga, largura da trilha
    forbid = [rect_box(k) for k in FORBID_VIAS(fps)]
    obst = []                             # (x0,y0,x1,y1, net) de todos os pads
    for fp in fps.values():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            obst.append((pcbnew.ToMM(bb.GetLeft()), pcbnew.ToMM(bb.GetTop()),
                         pcbnew.ToMM(bb.GetRight()), pcbnew.ToMM(bb.GetBottom()),
                         pad.GetNetname(), pad))
    vias = []

    def dist_box(x, y, b):
        dx = max(b[0] - x, 0, x - b[2])
        dy = max(b[1] - y, 0, y - b[3])
        return (dx * dx + dy * dy) ** 0.5

    def free_via(x, y, own):
        if not (VR + 0.5 < x < W - VR - 0.5 and VR + 0.5 < y < H - VR - 0.5):
            return False
        if any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in forbid):
            return False
        for b in obst:
            lim = 0.15 if b[4] == "GND" else CL
            if dist_box(x, y, b) < VR + lim:
                return False
        return all(((x - vx) ** 2 + (y - vy) ** 2) ** 0.5 >= 2 * VR + CL for vx, vy in vias)

    def free_track(x0, y0, x1, y1, own, TW):
        n = 12
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            for b in obst:
                if b[5] is own or b[4] == "GND":
                    continue
                if dist_box(x, y, b) < TW / 2 + CL:
                    return False
        return True

    n_ok, falhou = 0, []
    for ref, fp in sorted(fps.items()):
        c = fp.GetPosition()
        fx, fy = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
        for pad in fp.Pads():
            if pad.GetNetname() != "GND" or pad.GetAttribute() != pcbnew.PAD_ATTRIB_SMD:
                continue
            if any(p2.GetNetname() == "GND" and p2.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
                   for p2 in fp.Pads()):
                continue                  # já tem furo de GND (vias térmicas/THT)
            q = pad.GetPosition()
            px, py = pcbnew.ToMM(q.x), pcbnew.ToMM(q.y)
            bb = pad.GetBoundingBox()
            hw, hh = pcbnew.ToMM(bb.GetWidth()) / 2, pcbnew.ToMM(bb.GetHeight()) / 2
            tw = min(TW, 2 * min(hw, hh) - 0.05)   # passo fino: trilha mais fina que o pad
            dx, dy = px - fx, py - fy
            if abs(dx) < 1e-3 and abs(dy) < 1e-3:
                dirs = [(0, 1), (0, -1), (1, 0), (-1, 0)]
            elif abs(dx) >= abs(dy):
                s_ = 1 if dx > 0 else -1
                dirs = [(s_, 0), (0, 1), (0, -1), (-s_, 0)]
            else:
                s_ = 1 if dy > 0 else -1
                dirs = [(0, s_), (1, 0), (-1, 0), (0, -s_)]
            done = False
            for ux, uy in dirs:
                half = hw if ux else hh
                for d in (0.5, 0.75, 1.0, 1.4, 1.8):
                    for lat in (0, 0.5, -0.5, 0.9, -0.9):
                        vx = px + ux * (half + d) + (0 if ux else lat)
                        vy = py + uy * (half + d) + (lat if ux else 0)
                        if free_via(vx, vy, pad) and free_track(px, py, vx, vy, pad, tw):
                            t = pcbnew.PCB_TRACK(board)
                            t.SetStart(pcbnew.VECTOR2I(MM(px), MM(py)))
                            t.SetEnd(pcbnew.VECTOR2I(MM(vx), MM(vy)))
                            t.SetWidth(MM(tw)); t.SetLayer(pad.GetLayer() if pad.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu)
                            t.SetNet(gnd); t.SetLocked(True); board.Add(t)
                            v = pcbnew.PCB_VIA(board)
                            v.SetPosition(pcbnew.VECTOR2I(MM(vx), MM(vy)))
                            v.SetWidth(MM(2 * VR)); v.SetDrill(MM(0.3))
                            v.SetNet(gnd); v.SetLocked(True); board.Add(v)
                            vias.append((vx, vy))
                            obst.append((vx - VR, vy - VR, vx + VR, vy + VR, "GND", None))
                            done = True
                            break
                    if done: break
                if done: break
            if done:
                n_ok += 1
            else:
                falhou.append("%s.%s" % (ref, pad.GetNumber()))
    print("fan-out GND: %d vias; sem lugar: %s" % (n_ok, ", ".join(falhou) or "nenhum"))


def rect_box(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return (min(xs), min(ys), max(xs), max(ys))


def FORBID_VIAS(fps):
    """Áreas sem vias: sob o E22 (F.Cu) e a antena do ESP32 (mesmas de keepouts())."""
    c = fps["U3"].GetPosition(); ex, ey = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
    c = fps["U1"].GetPosition(); ax, ay = pcbnew.ToMM(c.x), pcbnew.ToMM(c.y)
    return [rect(ex - 10.6, ey - 17.8, ex + 10.6, ey + 16.8),
            rect(max(0, ax - 24), 0, min(W, ax + 24), ay - 6.75)]


def main():
    board, fps, nets = build(PLACE)
    outline(board)
    keepouts(board, fps)
    gnd_fanout(board, fps)
    planes(board, nets, pours="--no-pours" not in sys.argv)
    board.Save(PCB)
    print("ok:", len(fps), "footprints,", len(nets), "redes")


if __name__ == "__main__":
    if "--sync" in sys.argv:
        sync_netlist(PCB)
        print("campos e redes sincronizados com o esquema")
    elif "--dump" in sys.argv:
        board, fps, nets = build({})
        dump(fps, sys.argv[sys.argv.index("--dump") + 1].split(","))
    else:
        main()
