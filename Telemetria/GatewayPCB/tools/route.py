"""Roteia gateway.kicad_pcb com o Freerouting e preenche as zonas.

Uso (na pasta GatewayPCB, com o Python do KiCad):
  .../python3 tools/route.py [passes]

1. tira os preenchimentos (gen_pcb.POURS) (o Freerouting os trataria como
   planos e não acharia espaço para as trilhas);
2. exporta o .dsn, roda o Freerouting sem interface e importa o .ses;
3. recoloca os preenchimentos, preenche todas as zonas e salva.
"""
import os
import subprocess
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import gen_pcb  # noqa: E402

PCB = gen_pcb.PCB
FREEROUTING = os.path.expanduser(
    "~/Documents/KiCad/10.0/3rdparty/plugins/app_freerouting_kicad-plugin/jar/freerouting-2.5.0.jar")
WORK = os.path.join(PRJ, "tools", ".route")


def main():
    passes = sys.argv[1] if len(sys.argv) > 1 else "100"
    os.makedirs(WORK, exist_ok=True)
    dsn, ses = os.path.join(WORK, "gateway.dsn"), os.path.join(WORK, "gateway.ses")
    board = pcbnew.LoadBoard(PCB)
    for z in list(board.Zones()):
        if z.GetZoneName() in [n for _, _, n in gen_pcb.POURS]:
            board.Remove(z)
    if not pcbnew.ExportSpecctraDSN(board, dsn):
        raise SystemExit("falha ao exportar o DSN")
    if os.path.exists(ses):
        os.remove(ses)
    cmd = ["java", "-jar", FREEROUTING, "-de", dsn, "-do", ses, "-mp", passes,
           "--gui.enabled=false"]
    print(" ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)
    if not os.path.exists(ses):
        raise SystemExit("o Freerouting não gerou o .ses")
    if not pcbnew.ImportSpecctraSES(board, ses):
        raise SystemExit("falha ao importar o SES")
    gen_pcb.add_pours(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(PCB)


if __name__ == "__main__":
    main()
