#!/usr/bin/env python3
"""Generate the LoRa->MQTT gateway schematic (KiCad 9).

Every pin gets a short wire stub ending in a net label (or a power symbol),
so connectivity is defined only by the NETLIST below. Re-running overwrites
gateway.kicad_sch: once you start editing the schematic by hand in KiCad,
stop using this script.

    python3 tools/gen_sch.py
"""
import math
import os
import sys
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sexp import Sym, dump, find, first, parse  # noqa: E402

PRJ = os.path.dirname(HERE)
KICAD_SYM = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols"
PROJECT = "gateway"
ROOT_UUID = "6f1d3a52-6c1e-4b8e-9d7a-0a5e3c1f2b01"

POWER_NETS = {"GND": "power:GND", "+3V3": "power:+3V3", "+5V": "power:+5V"}
NEEDS_FLAG = ["+3V3", "+3V3A", "GND", "VIN_P"]

# ---------------------------------------------------------------------------
# Parts: ref, lib_id, value, footprint, LCSC, {pin_number: net}, group, rot
# net None = no-connect flag.  Passives default to horizontal (rot 90).
# ---------------------------------------------------------------------------
R0603 = "Resistor_SMD:R_0603_1608Metric"
C0603 = "Capacitor_SMD:C_0603_1608Metric"
C0805 = "Capacitor_SMD:C_0805_2012Metric"
LED0603 = "LED_SMD:LED_0603_1608Metric"

PARTS = []


def part(ref, lib, value, fp, lcsc, pins, group, rot=0, desc=""):
    PARTS.append(dict(ref=ref, lib=lib, value=value, fp=fp, lcsc=lcsc,
                      pins=pins, group=group, rot=rot, desc=desc))


def R(ref, value, a, b, group, lcsc="", fp=R0603):
    part(ref, "Device:R", value, fp, lcsc, {"1": a, "2": b}, group, 90)


def C(ref, value, a, b, group, lcsc="", fp=C0603):
    part(ref, "Device:C", value, fp, lcsc, {"1": a, "2": b}, group, 90)


# ---- Entrada 5 V DC protegida (fonte externa) ----------------------------
# J1 -> F1 (PTC, reserva) -> Q1 (polaridade invertida) -> D1 (surtos) -> U6 eFuse.
# U6 TPS25200: limita a saída em 5,4 V (OVC), desliga com IN > 7,6 V (OVLO),
# aguenta 20 V na entrada e limita a corrente em ~2 A (R29).
G = "pwr"
part("J1", "Connector:Screw_Terminal_01x02", "5V DC",
     "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
     "C8465", {"1": "VIN", "2": "GND"}, G, 0, "Entrada 5 V DC: 1 = +5 V, 2 = GND")
part("F1", "Device:Polyfuse", "1.5A 30V", "Fuse:Fuse_1812_4532Metric",
     "C52748007", {"1": "VIN", "2": "VIN_F"}, G, 90, "PTC 1812, 1,5 A hold / 3 A trip, >= 30 V: abre se o TVS conduzir")
part("Q1", "Transistor_FET:AO3401A", "AO3401A", "Package_TO_SOT_SMD:SOT-23",
     "C15127", {"3": "VIN_F", "2": "VIN_P", "1": "Q1_G"}, G, 0,
     "P-MOSFET contra polaridade invertida (IN do eFuse não aceita negativo)")
R("R27", "10k", "Q1_G", "GND", G, "C25804")
part("D6", "Device:D_Zener", "BZT52C10", "Diode_SMD:D_SOD-123", "C2103",
     {"1": "VIN_P", "2": "Q1_G"}, G, 0, "Limita Vgs do Q1 a 10 V")
part("D1", "Device:D_Zener", "SMBJ12A", "Diode_SMD:D_SMB", "C383703",
     {"1": "VIN_P", "2": "GND"}, G, 0, "TVS 12 V: segura surtos abaixo dos 20 V máx. do U6")
C("C28", "10uF 50V", "VIN_P", "GND", G, "C440198", C0805)
C("C29", "100nF", "VIN_P", "GND", G, "C14663")
part("U6", "gateway:TPS25200", "TPS25200DRVR",
     "Package_SON:WSON-6-1EP_2x2mm_P0.65mm_EP1x1.6mm_ThermalVias", "C128401",
     {"6": "VIN_P", "4": "EFUSE_EN", "1": "+5V", "3": "PWR_FLT", "2": "EFUSE_ILIM",
      "5": "GND", "7": "GND"}, G, 0, "eFuse 5 V com proteção de sobretensão")
R("R28", "100k", "VIN_P", "EFUSE_EN", G, "C25803")
part("D7", "Device:D_Zener", "BZT52C5V6", "Diode_SMD:D_SOD-123", "C328616",
     {"1": "EFUSE_EN", "2": "GND"}, G, 0, "EN abaixo dos 7 V máx. com até 20 V na entrada")
R("R29", "47k 1%", "EFUSE_ILIM", "GND", G, "C2907042")
R("R30", "10k", "+3V3", "PWR_FLT", G, "C25804")
part("C1", "Device:C_Polarized", "470uF 16V", "Capacitor_SMD:CP_Elec_8x10.5",
     "C48615109", {"1": "+5V", "2": "GND"}, G, 0)
C("C2", "100nF", "+5V", "GND", G, "C14663")

# ---- USB-C (programação / alimentação de bancada) -------------------------
G = "pwr"
part("J2", "Connector:USB_C_Receptacle_USB2.0_16P", "USB-C",
     "Connector_USB:USB_C_Receptacle_HRO_TYPE-C-31-M-12", "C165948",
     {"A4": "VBUS", "A5": "USB_CC1", "B5": "USB_CC2", "A6": "USB_DP", "B6": "USB_DP",
      "A7": "USB_DN", "B7": "USB_DN", "A8": None, "B8": None, "A1": "GND", "S1": "GND"},
     G, 0)
R("R1", "5.1k", "USB_CC1", "GND", G, "C23186")
R("R2", "5.1k", "USB_CC2", "GND", G, "C23186")
part("U4", "Power_Protection:USBLC6-2SC6", "USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6",
     "C7519", {"1": "USB_DN", "6": "USB_DN", "3": "USB_DP", "4": "USB_DP",
               "2": "GND", "5": "VBUS"}, G, 0)
part("D2", "Device:D_Schottky", "SS34", "Diode_SMD:D_SMA", "C8678",
     {"1": "+5V", "2": "VBUS"}, G, 0, "USB alimenta a placa sem a fonte externa (bancada)")

# ---- 5V -> 3V3 buck -------------------------------------------------------
G = "buck"
# AP63301 (3 A, 500 kHz, ajustável): mesma pinagem do AP63203, que está sem estoque.
# Símbolo do AP63200WU (mesma pinagem). Vout = 0,8 V x (1 + R31/R32) = 0,8 x (1 + 75/24) = 3,30 V.
part("U2", "Regulator_Switching:AP63200WU", "AP63301WU-7", "Package_TO_SOT_SMD:TSOT-23-6",
     "C2158003", {"3": "+5V", "2": "+5V", "4": "GND", "6": "BST", "5": "SW", "1": "BUCK_FB"}, G, 0,
     "Buck 3,3 V / 3 A")
R("R31", "75k 1%", "+3V3", "BUCK_FB", G, "C23242")
R("R32", "24k 1%", "BUCK_FB", "GND", G, "C23352")
C("C30", "56pF", "+3V3", "BUCK_FB", G, "C39148")
C("C3", "10uF 50V", "+5V", "GND", G, "C440198", C0805)
C("C4", "100nF", "+5V", "GND", G, "C14663")
C("C5", "100nF", "BST", "SW", G, "C14663")
part("L1", "Device:L", "4.7uH 2.3A", "Inductor_SMD:L_Changjiang_FNR4030S", "C167874",
     {"1": "SW", "2": "+3V3"}, G, 90)
C("C6", "22uF", "+3V3", "GND", G, "C45783", C0805)
C("C7", "22uF", "+3V3", "GND", G, "C45783", C0805)
R("R3", "1k", "+3V3", "LED_PWR", G, "C21190")
part("D3", "Device:LED", "PWR verde", LED0603, "C51933293", {"2": "LED_PWR", "1": "GND"}, G, 0)

# ---- ESP32-S3 -------------------------------------------------------------
G = "mcu"
NC = None
part("U1", "RF_Module:ESP32-S3-WROOM-1", "ESP32-S3-WROOM-1-N16R8",
     "RF_Module:ESP32-S3-WROOM-1", "C2913202", {
         "2": "+3V3", "1": "GND", "3": "EN", "27": "BOOT",
         "13": "USB_DN", "14": "USB_DP",
         "39": "LED_LORA", "38": "LED_STAT", "4": "ONEWIRE",
         "10": "I2C_SDA", "11": "I2C_SCL",
         "12": "LORA_NSS", "17": "LORA_SCK", "18": "LORA_MOSI", "19": "LORA_MISO",
         "20": "LORA_RST", "21": "LORA_BUSY", "22": "LORA_DIO1",
         "8": "LORA_RXEN", "9": "LORA_TXEN",
         "24": "ETH_SCK", "25": "ETH_MISO", "34": "ETH_MOSI", "35": "ETH_CS",
         "33": "ETH_INT", "32": "ETH_RST",
         "37": "UART_TX", "36": "UART_RX",
         "15": NC, "5": "PWR_FLT", "6": NC, "7": NC, "23": NC, "28": NC, "29": NC,
         "30": NC, "31": NC, "26": NC, "16": NC}, G, 0)
C("C8", "10uF 50V", "+3V3", "GND", G, "C440198", C0805)
C("C9", "100nF", "+3V3", "GND", G, "C14663")
R("R4", "10k", "+3V3", "EN", G, "C25804")
C("C10", "1uF", "EN", "GND", G, "C15849")
part("SW1", "Switch:SW_Push", "RESET", "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A", "C318884",
     {"1": "EN", "2": "GND"}, G, 0)
R("R5", "10k", "+3V3", "BOOT", G, "C25804")
part("SW2", "Switch:SW_Push", "BOOT", "Button_Switch_SMD:SW_Push_1P1T_XKB_TS-1187A", "C318884",
     {"1": "BOOT", "2": "GND"}, G, 0)

# ---- Periféricos ----------------------------------------------------------
G = "io"
R("R6", "1k", "LED_LORA", "LED_LORA_A", G, "C21190")
part("D4", "Device:LED", "LoRa azul", LED0603, "C2288", {"2": "LED_LORA_A", "1": "GND"}, G, 0)
R("R7", "1k", "LED_STAT", "LED_STAT_A", G, "C21190")
part("D5", "Device:LED", "STATUS amarelo", LED0603, "C965802", {"2": "LED_STAT_A", "1": "GND"}, G, 0)
part("J3", "Connector:Screw_Terminal_01x03", "DS18B20",
     "TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-3-5.08_1x03_P5.08mm_Horizontal",
     "C72334", {"1": "GND", "2": "ONEWIRE", "3": "+3V3"}, G, 0, "1 = GND, 2 = DQ, 3 = VDD")
R("R8", "4.7k", "+3V3", "ONEWIRE", G, "C23162")
part("J4", "Connector_Generic:Conn_01x04", "OLED I2C",
     "Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical", "C2905435",
     {"1": "GND", "2": "+3V3", "3": "I2C_SCL", "4": "I2C_SDA"}, G, 0,
     "SSD1306 0,96\": GND VCC SCL SDA")
R("R9", "4.7k", "+3V3", "I2C_SCL", G, "C23162")
R("R10", "4.7k", "+3V3", "I2C_SDA", G, "C23162")
part("J5", "Connector_Generic:Conn_01x03", "UART debug",
     "Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical", "C49257",
     {"1": "UART_TX", "2": "UART_RX", "3": "GND"}, G, 0)

# ---- LoRa E22-900M30S -----------------------------------------------------
G = "lora"
part("U3", "gateway:E22-900M30S", "E22-900M30S", "gateway:E22-900M30S", "C411294", {
    "1": "GND", "2": "GND", "3": "GND", "4": "GND", "5": "GND", "11": "GND",
    "12": "GND", "20": "GND", "22": "GND",
    "6": "LORA_RXEN", "7": "LORA_TXEN", "8": None, "9": "+5V", "10": "+5V",
    "13": "LORA_DIO1", "14": "LORA_BUSY", "15": "LORA_RST", "16": "LORA_MISO",
    "17": "LORA_MOSI", "18": "LORA_SCK", "19": "LORA_NSS", "21": None}, G, 0,
    "Antena pelo conector IPEX do módulo; pino ANT livre")
part("C11", "Device:C_Polarized", "220uF 10V", "Capacitor_SMD:CP_Elec_6.3x7.7", "C401650",
     {"1": "+5V", "2": "GND"}, G, 0)
C("C12", "10uF 50V", "+5V", "GND", G, "C440198", C0805)
C("C13", "100nF", "+5V", "GND", G, "C14663")
R("R11", "10k", "+3V3", "LORA_NSS", G, "C25804")
R("R12", "10k", "LORA_RXEN", "GND", G, "C25804")
R("R13", "10k", "LORA_TXEN", "GND", G, "C25804")

# ---- W5500 + RJ45 ---------------------------------------------------------
G = "eth"
part("U5", "Interface_Ethernet:W5500", "W5500", "Package_QFP:LQFP-48_7x7mm_P0.5mm",
     "C32843", {
         "33": "ETH_SCK", "35": "ETH_MOSI", "34": "ETH_MISO", "32": "ETH_CS",
         "36": "ETH_INT", "37": "ETH_RST",
         "43": "+3V3", "44": "+3V3", "45": "+3V3",
         "23": "GND", "38": "GND", "39": "GND", "40": "GND", "41": "GND", "42": "GND",
         "30": "ETH_XI", "31": "ETH_XO",
         "1": "ETH_TXN", "2": "ETH_TXP", "5": "ETH_RXN", "6": "ETH_RXP",
         "25": "ETH_LINK", "27": "ETH_ACT", "24": None, "26": None,
         "10": "ETH_EXRES", "18": None, "20": "ETH_TOCAP", "22": "ETH_1V2",
         "28": "+3V3", "4": "+3V3A", "29": "GND", "3": "GND"}, G, 0)
part("FB1", "Device:FerriteBead", "120R@100MHz", "Inductor_SMD:L_0603_1608Metric", "C14709",
     {"1": "+3V3", "2": "+3V3A"}, G, 90, "Separa AVDD do VDD digital")
for i, ref in enumerate(["C14", "C15", "C16", "C17"]):
    C(ref, "100nF", "+3V3A", "GND", G, "C14663")
C("C18", "10uF 50V", "+3V3A", "GND", G, "C440198", C0805)
C("C19", "100nF", "+3V3", "GND", G, "C14663")
part("Y1", "Device:Crystal_GND24", "25MHz", "Crystal:Crystal_SMD_3225-4Pin_3.2x2.5mm",
     "C70582", {"1": "ETH_XI", "3": "ETH_XO_X", "2": "GND", "4": "GND"}, G, 0)
R("R14", "0R", "ETH_XO", "ETH_XO_X", G, "C21189")
R("R15", "1M", "ETH_XI", "ETH_XO", G, "C22935")
C("C20", "12pF", "ETH_XI", "GND", G, "C38523")
C("C21", "12pF", "ETH_XO_X", "GND", G, "C38523")
R("R16", "12.4k 1%", "ETH_EXRES", "GND", G, "C22865")
C("C22", "4.7uF", "ETH_TOCAP", "GND", G, "C19666")
C("C23", "10nF", "ETH_1V2", "GND", G, "C1589")
R("R17", "10k", "+3V3", "ETH_RST", G, "C25804")
R("R18", "10k", "+3V3", "ETH_INT", G, "C25804")
R("R19", "10k", "+3V3", "ETH_CS", G, "C25804")
R("R20", "49.9R 1%", "ETH_TXN", "+3V3A", G, "C23185")
R("R21", "49.9R 1%", "ETH_TXP", "+3V3A", G, "C23185")
R("R22", "10R 1%", "+3V3A", "ETH_TCT", G, "C22859")
C("C24", "22nF", "ETH_TCT", "GND", G, "C21122")
C("C25", "6.8nF", "ETH_RXP", "ETH_RDP", G, "C1631")
C("C26", "6.8nF", "ETH_RXN", "ETH_RDN", G, "C1631")
R("R23", "49.9R 1%", "ETH_RXP", "ETH_RCT", G, "C23185")
R("R24", "49.9R 1%", "ETH_RXN", "ETH_RCT", G, "C23185")
C("C27", "10nF", "ETH_RCT", "GND", G, "C1589")
part("J6", "Connector:RJ45_Hanrun_HR911105A_Horizontal", "HR911105A",
     "Connector_RJ:RJ45_Hanrun_HR911105A_Horizontal", "C12074", {
         "1": "ETH_TXP", "2": "ETH_TXN", "3": "ETH_RDP", "6": "ETH_RDN",
         "4": "ETH_TCT", "5": "ETH_RCT", "8": "GND", "SH": "GND",
         "12": "+3V3", "11": "ETH_LINK_K", "9": "+3V3", "10": "ETH_ACT_K"}, G, 0)
R("R25", "330R", "ETH_LINK", "ETH_LINK_K", G, "C105881")
R("R26", "330R", "ETH_ACT", "ETH_ACT_K", G, "C105881")

# ---- Mecânica -------------------------------------------------------------
G = "mech"
for i in range(1, 5):
    part("H%d" % i, "Mechanical:MountingHole", "M3", "MountingHole:MountingHole_3.2mm_M3",
         "", {}, G, 0)

_refs = [p["ref"] for p in PARTS]
assert len(_refs) == len(set(_refs)), "refs duplicadas: %s" % sorted({r for r in _refs if _refs.count(r) > 1})

# Region of the A2 sheet for each group: x0, y0, width, title
REGIONS = {
    "pwr":  (20, 25, 355, "1. ALIMENTAÇÃO: entrada 5 V DC protegida (eFuse) e USB-C"),
    "buck": (385, 25, 190, "2. 5 V -> 3,3 V (buck AP63301)"),
    "mcu":  (20, 132, 230, "3. ESP32-S3"),
    "lora": (260, 132, 150, "4. LoRa E22-900M30S (SX1262 + PA 30 dBm)"),
    "io":   (420, 132, 155, "5. Periféricos (LEDs, DS18B20, OLED, UART)"),
    "eth":  (20, 250, 555, "6. Ethernet W5500 + RJ45 com magnéticos"),
    "mech": (500, 202, 75, "7. Furos de fixação"),
}
# Parts placed first in their group (big symbols side by side)
FIRST = {"U5", "J6", "Y1", "J2", "U6", "Q1"}

NOTES = [
    "NOTAS DE PROJETO",
    "- Alimentação: fonte externa 5 V >= 2 A (ex.: Mean Well certificada) no J1.",
    "  U6 eFuse TPS25200 (OVP 5,4 V, corte > 7,6 V, ~2 A); Q1 polaridade; D1/F1 surtos.",
    "- E22: antena pelo IPEX do módulo + pigtail SMA de painel; pino ANT (21) livre.",
    "  Sem trilhas sob o módulo (top inteiro GND), conforme manual Ebyte.",
    "- E22 alimentado em +5V (>= 5 V garante 30 dBm); lógica 3,3 V direto do ESP32.",
    "- W5500: pares TX/RX curtos e simétricos até o RJ45; terminação conforme",
    "  referência WIZnet W5500-Ref-RJ45WithMag.",
    "- Pinos: LoRa NSS8 SCK9 MOSI10 MISO11 RST12 BUSY13 DIO1 14 RXEN15 TXEN16;",
    "  ETH SCK47 MISO48 MOSI41 CS42 INT40 RST39; I2C SDA17 SCL18; 1-Wire IO4;",
    "  LED LoRa IO1, LED status IO2; falha do eFuse IO5; USB nativo IO19/20.",
]

# ---------------------------------------------------------------------------


def uid():
    return str(uuid.uuid4())


_libcache = {}


def load_lib(name):
    if name not in _libcache:
        path = (os.path.join(PRJ, "lib", "gateway.kicad_sym") if name == "gateway"
                else os.path.join(KICAD_SYM, name + ".kicad_sym"))
        root = parse(open(path, encoding="utf-8").read())
        _libcache[name] = {s[1]: s for s in find(root, "symbol")}
    return _libcache[name]


def flat_symbol(lib_id):
    """Return the symbol S-expr (flattened if it extends another), renamed lib:name."""
    lib, name = lib_id.split(":")
    syms = load_lib(lib)
    s = syms[name]
    ext = first(s, "extends")
    if ext:
        parent = syms[ext[1]]
        out = [Sym("symbol"), lib_id]
        child_props = {p[1]: p for p in find(s, "property")}
        for e in parent[2:]:
            if isinstance(e, list) and e[0] == "property" and e[1] in child_props:
                out.append(child_props.pop(e[1]))
            elif isinstance(e, list) and e[0] == "symbol":
                sub = list(e)
                sub[1] = sub[1].replace(ext[1], name, 1)
                out.append(sub)
            else:
                out.append(e)
        # child-only properties
        idx = max(i for i, e in enumerate(out) if isinstance(e, list) and e[0] == "property")
        for p in child_props.values():
            idx += 1
            out.insert(idx, p)
        return out
    out = list(s)
    out[1] = lib_id
    return out


def sym_pins(symexpr):
    """Pins of unit 1 / body style 1: number -> (x, y, angle, hidden, name)."""
    pins = {}
    for sub in find(symexpr, "symbol"):
        tail = sub[1].rsplit("_", 2)
        unit, style = int(tail[-2]), int(tail[-1])
        if unit not in (0, 1) or style not in (0, 1):
            continue
        for p in find(sub, "pin"):
            at = first(p, "at")
            hidden = Sym("hide") in p or (first(p, "hide") is not None
                                           and first(p, "hide")[1:] != [Sym("no")])
            num = first(p, "number")[1]
            pins.setdefault(num, (float(at[1]), float(at[2]), float(at[3]), hidden,
                                  first(p, "name")[1], str(p[1])))
    return pins


def xf(px, py, rot):
    """Symbol-local (y up) -> schematic offset (y down) for rotation rot (CCW)."""
    a = math.radians(rot)
    x = px * math.cos(a) - py * math.sin(a)
    y = px * math.sin(a) + py * math.cos(a)
    return x, -y


def snap(v, g=1.27):
    return round(round(v / g) * g, 4)


STUB = 2.54


class Sheet:
    def __init__(self):
        self.items = []
        self.lib_ids = set()
        self.pwr_n = 0

    def add(self, x):
        self.items.append(x)

    def text(self, s, x, y, size=1.27, bold=False):
        font = [Sym("font"), [Sym("size"), size, size]]
        if bold:
            font.append([Sym("bold"), Sym("yes")])
        self.add([Sym("text"), s, [Sym("exclude_from_sim"), Sym("no")],
                  [Sym("at"), x, y, 0],
                  [Sym("effects"), font, [Sym("justify"), Sym("left"), Sym("bottom")]],
                  [Sym("uuid"), uid()]])

    def wire(self, x1, y1, x2, y2):
        self.add([Sym("wire"), [Sym("pts"), [Sym("xy"), x1, y1], [Sym("xy"), x2, y2]],
                  [Sym("stroke"), [Sym("width"), 0], [Sym("type"), Sym("default")]],
                  [Sym("uuid"), uid()]])

    def label(self, net, x, y, ang):
        just = Sym("left") if ang in (0, 90) else Sym("right")
        self.add([Sym("label"), net, [Sym("at"), x, y, ang],
                  [Sym("effects"), [Sym("font"), [Sym("size"), 1.27, 1.27]],
                   [Sym("justify"), just, Sym("bottom")]],
                  [Sym("uuid"), uid()]])

    def noconn(self, x, y):
        self.add([Sym("no_connect"), [Sym("at"), x, y], [Sym("uuid"), uid()]])

    def symbol(self, lib_id, ref, value, x, y, rot, fp="", lcsc="", desc="",
               pins=(), hide_ref=False, ref_xy=None, val_xy=None):
        self.lib_ids.add(lib_id)
        hide = [Sym("hide"), Sym("yes")]
        f = [Sym("font"), [Sym("size"), 1.27, 1.27]]
        rx, ry = ref_xy or (x, y - 2.54)
        vx, vy = val_xy or (x, y + 2.54)
        # KiCad stores field angles combined with the symbol's: rot keeps text horizontal
        fa = rot % 180
        props = [
            [Sym("property"), "Reference", ref, [Sym("at"), rx, ry, fa],
             [Sym("effects"), f] + ([hide] if hide_ref else [])],
            [Sym("property"), "Value", value, [Sym("at"), vx, vy, fa],
             [Sym("effects"), f] + ([hide] if hide_ref and ref.startswith("#FLG") else [])],
            [Sym("property"), "Footprint", fp, [Sym("at"), x, y, 0], [Sym("effects"), f, hide]],
            [Sym("property"), "Datasheet", "~", [Sym("at"), x, y, 0], [Sym("effects"), f, hide]],
            [Sym("property"), "Description", desc, [Sym("at"), x, y, 0], [Sym("effects"), f, hide]],
        ]
        if lcsc is not None and not ref.startswith("#"):
            props.append([Sym("property"), "LCSC", lcsc, [Sym("at"), x, y, 0],
                          [Sym("effects"), f, hide]])
        node = [Sym("symbol"), [Sym("lib_id"), lib_id], [Sym("at"), x, y, rot],
                [Sym("unit"), 1], [Sym("exclude_from_sim"), Sym("no")],
                [Sym("in_bom"), Sym("no") if ref.startswith(("#", "H")) else Sym("yes")],
                [Sym("on_board"), Sym("no") if ref.startswith("#") else Sym("yes")],
                [Sym("dnp"), Sym("no")], [Sym("uuid"), uid()]] + props
        for n in pins:
            node.append([Sym("pin"), n, [Sym("uuid"), uid()]])
        node.append([Sym("instances"), [Sym("project"), PROJECT,
                     [Sym("path"), "/" + ROOT_UUID, [Sym("reference"), ref], [Sym("unit"), 1]]]])
        self.add(node)

    def power(self, net, x, y, out=None):
        """Power symbol at (x, y) pointing along the stub direction `out`."""
        self.pwr_n += 1
        gnd = net == "GND"
        if out is None:
            out = (0, 1) if gnd else (0, -1)
        # GND graphic points down at rot 0, supply symbols point up at rot 0
        if gnd:
            rot = {(0, 1): 0, (1, 0): 90, (0, -1): 180, (-1, 0): 270}[out]
        else:
            rot = {(0, -1): 0, (-1, 0): 90, (0, 1): 180, (1, 0): 270}[out]
        d = 5.08 if out[1] else 3.3
        self.symbol(POWER_NETS[net], "#PWR%03d" % self.pwr_n, net, x, y, rot,
                    pins=["1"], hide_ref=True,
                    val_xy=(snap(x + out[0] * (d + len(net) * 0.7)), snap(y + out[1] * d)))

    def flag(self, x, y):
        self.pwr_n += 1
        self.symbol("power:PWR_FLAG", "#FLG%03d" % self.pwr_n, "PWR_FLAG", x, y, 0,
                    pins=["1"], hide_ref=True)


def pin_geometry(p, rot):
    """Absolute offset of a pin's tip and its outward unit vector (screen coords)."""
    px, py, pa, hidden, name, ptype = p
    ox, oy = xf(px, py, rot)
    out = math.radians(pa + rot + 180)
    return ox, oy, (round(math.cos(out)), -round(math.sin(out)))


def label_len(net):
    return 1.0 * len(net) + 1.5


def footprint_box(pt):
    """Bounding box (relative to symbol origin) incl. stubs and labels."""
    sym = flat_symbol(pt["lib"])
    pins = sym_pins(sym)
    xs, ys = [0.0], [0.0]
    for num, p in pins.items():
        ox, oy, (dx, dy) = pin_geometry(p, pt["rot"])
        net = pt["pins"].get(num, "")
        ext = STUB + (label_len(net) if net and net not in POWER_NETS else 6)
        xs += [ox, ox + dx * ext]
        ys += [oy, oy + dy * ext]
    # leave room for reference / value text
    return min(xs) - 2, min(ys) - 5, max(xs) + 2, max(ys) + 5


def build():
    sh = Sheet()
    nets = {}
    for g, (x0, y0, w, title) in REGIONS.items():
        sh.text(title, x0, y0, 2.0, True)
        cx, cy, row_h = x0, y0 + 6, 0
        group = [p for p in PARTS if p["group"] == g]
        group.sort(key=lambda p: p["ref"] not in FIRST)
        for pt in group:
            bx0, by0, bx1, by1 = footprint_box(pt)
            bw, bh = bx1 - bx0, by1 - by0
            if cx + bw > x0 + w and cx > x0:
                cx, cy, row_h = x0, cy + row_h + 2, 0
            sx, sy = snap(cx - bx0, 2.54), snap(cy - by0, 2.54)
            place(sh, pt, sx, sy, nets, (bx0, by0, bx1, by1))
            cx += bw + 3
            row_h = max(row_h, bh)
    # PWR_FLAGs
    fx, fy = 425, 232
    for i, net in enumerate(NEEDS_FLAG):
        x, y = snap(fx + i * 25.4, 2.54), snap(fy, 2.54)
        sh.flag(x, y)
        sh.wire(x, y, x, y + STUB)
        if net in POWER_NETS:
            sh.power(net, x, y + STUB)
        else:
            sh.label(net, x, y + STUB, 0)
    sh.text("PWR_FLAG (ERC)", fx - 5, fy - 8)
    # notes
    nx, ny = 260, 212
    for i, line in enumerate(NOTES):
        sh.text(line, nx, ny + i * 3.0, 1.5 if i == 0 else 1.27, i == 0)
    return sh, nets


def place(sh, pt, sx, sy, nets, box):
    sym = flat_symbol(pt["lib"])
    pins = sym_pins(sym)
    for num in pt["pins"]:
        if num not in pins:
            raise SystemExit("%s: pin %s not in %s" % (pt["ref"], num, pt["lib"]))
    rot = pt["rot"]
    bx0, by0, bx1, by1 = box
    sh.symbol(pt["lib"], pt["ref"], pt["value"], sx, sy, rot, pt["fp"], pt["lcsc"],
              pt["desc"], pins=list(pins.keys()),
              ref_xy=(snap(sx + (bx0 + bx1) / 2), snap(sy + by0 + 3)),
              val_xy=(snap(sx + (bx0 + bx1) / 2), snap(sy + by1 - 1.5)))
    done = set()
    for num, p in pins.items():
        ox, oy, (dx, dy) = pin_geometry(p, rot)
        x, y = snap(sx + ox), snap(sy + oy)
        if (x, y) in done:
            continue
        hidden, ptype = p[3], p[5]
        if num not in pt["pins"]:
            if hidden or ptype == "no_connect":
                continue
            raise SystemExit("%s: pin %s (%s) not assigned" % (pt["ref"], num, p[4]))
        done.add((x, y))
        net = pt["pins"][num]
        if net is None:
            sh.noconn(x, y)
            continue
        nets.setdefault(net, set()).add((pt["ref"], num))
        ex, ey = snap(x + dx * STUB), snap(y + dy * STUB)
        sh.wire(x, y, ex, ey)
        if net in POWER_NETS:
            sh.power(net, ex, ey, (dx, dy))
        else:
            ang ={(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[(dx, dy)]
            sh.label(net, ex, ey, ang)
    # stacked hidden pins share nets with the visible pin at the same spot
    for num, p in pins.items():
        net = pt["pins"].get(num)
        if net:
            nets.setdefault(net, set()).add((pt["ref"], num))


def write(sh):
    libsyms = [Sym("lib_symbols")] + [flat_symbol(l) for l in sorted(sh.lib_ids)]
    doc = [Sym("kicad_sch"), [Sym("version"), 20250114], [Sym("generator"), "eeschema"],
           [Sym("generator_version"), "9.0"], [Sym("uuid"), ROOT_UUID],
           [Sym("paper"), "A2"],
           [Sym("title_block"), [Sym("title"), "Gateway LoRa -> MQTT"],
            [Sym("rev"), "0.1"],
            [Sym("comment"), 1, "ESP32-S3-WROOM-1 + E22-900M30S + W5500, entrada 5 V DC protegida"]],
           libsyms] + sh.items + [
           [Sym("sheet_instances"), [Sym("path"), "/", [Sym("page"), "1"]]],
           [Sym("embedded_fonts"), Sym("no")]]
    with open(os.path.join(PRJ, PROJECT + ".kicad_sch"), "w", encoding="utf-8") as f:
        f.write(dump(doc) + "\n")


def expected_nets():
    nets = {}
    for pt in PARTS:
        sym = flat_symbol(pt["lib"])
        pins = sym_pins(sym)
        # hidden pins stacked on an assigned pin inherit its net
        pos = {}
        for num, p in pins.items():
            pos.setdefault((p[0], p[1]), []).append(num)
        for num, net in pt["pins"].items():
            if net is None:
                continue
            p = pins[num]
            for other in pos[(p[0], p[1])]:
                nets.setdefault(net, set()).add((pt["ref"], other))
    return nets


if __name__ == "__main__":
    sheet, _ = build()
    write(sheet)
    import json
    json.dump({k: sorted(v) for k, v in expected_nets().items()},
              open(os.path.join(HERE, "expected_nets.json"), "w"), indent=1)
    print("ok:", len(PARTS), "parts")
