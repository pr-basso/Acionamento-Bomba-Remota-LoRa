# Gateway LoRa → MQTT — placa própria (KiCad 10)

Substitui a Heltec WiFi LoRa 32 V4 + módulo W5500 avulso por uma placa única, alimentada por uma **fonte externa de 5 V** (a placa não tem estágio de rede):

| Bloco | Componente | Observação |
|---|---|---|
| Entrada 5 V | J1 borne → F1 PTC → Q1 AO3401A → D1 SMBJ12A → **U6 eFuse TPS25200** → +5V (C1 470 µF) | Fonte externa 5 V ≥ 2 A; falha do eFuse no GPIO 5 |
| USB-C | J2 + U4 USBLC6 (ESD) + D2 SS34 | Programação pelo USB nativo do S3; alimenta a placa na bancada sem a fonte externa |
| 3,3 V | U2 **AP63301WU-7** buck 3 A, 500 kHz + L1 4,7 µH (FNR4030S, 2,3 A / sat. 3,2 A), divisor R31 75k / R32 24k, C30 56 pF | Carga real ≈ 0,5 A |
| MCU | U1 **ESP32-S3-WROOM-1-N16R8** | Botões RESET (SW1) e BOOT (SW2) |
| LoRa | U3 **E22-900M30S** (SX1262 + PA 30 dBm) em +5 V | Antena pelo IPEX do módulo; pino ANT livre |
| Ethernet | U5 **W5500** + J6 HR911105A (RJ45 com magnéticos) | Terminação conforme referência WIZnet *W5500-Ref-RJ45WithMag* |
| Extras | J3 borne DS18B20 (4,7k), J4 OLED I2C, J5 UART, LEDs PWR/LoRa/Status | |

Arquivos:
- `gateway.kicad_pro` / `gateway.kicad_sch` / `gateway.kicad_pcb`: projeto, esquema e placa (abrir no KiCad 10)
- `gateway_3d.png`: vista 3D da placa (J2 e J6 aparecem sem modelo 3D)
- `fab/`: arquivos para a JLCPCB: `gateway_gerbers.zip` (Gerber + furação), `gateway_bom_jlcpcb.csv` e `gateway_cpl_jlcpcb.csv` (posição para montagem)
- `gateway.pdf`: esquema em PDF
- `gateway_bom_jlcpcb.csv`: BOM no formato da JLCPCB (Comment, Designator, Footprint, JLCPCB Part #), agrupada pelo código LCSC (a JLCPCB recusa duas linhas com o mesmo código): `kicad-cli sch export bom --fields 'Value,Reference,Footprint,LCSC,${QUANTITY}' --labels 'Comment,Designator,Footprint,JLCPCB Part #,Qty' --group-by LCSC --ref-range-delimiter '' gateway.kicad_sch`
- `lib/`: símbolo, footprint e modelo 3D do E22-900M30S (footprint/3D do LCSC C411294 via easyeda2kicad, conferidos com o manual Ebyte v1.2)
- `tools/gen_sch.py`: gerador do esquema (netlist em Python). **Depois de editar o esquema à mão no KiCad, não rode mais o gerador**, porque ele sobrescreve o arquivo.
- `tools/gen_pcb.py`, `tools/route.py`, `tools/silk.py`: geração da placa (ver "PCB" abaixo). Mesma regra: depois de editar a placa à mão, não rode mais `gen_pcb.py` nem `route.py`.

## Alimentação

A placa não tem estágio de rede: um conversor AC/DC isolado próprio (flyback com transformador, filtro EMI, distâncias de isolação) só é seguro depois de ensaios de rigidez dielétrica, EMI e temperatura que não dá para fazer só no projeto. A rede fica numa **fonte externa certificada de 5 V ≥ 2 A** (ex.: Mean Well HDR-15-5 de trilho DIN ou IRM-20-5), e a placa protege a própria entrada, nesta ordem:

1. **F1 (PTC 1812, 1,5 A hold / 3 A trip, ≥ 30 V)**: reserva. Só abre se o D1 ficar conduzindo (fonte de 24 V ligada por engano, por exemplo).
2. **Q1 (AO3401A, P-MOSFET)**: bloqueia polaridade invertida, sem a queda de um diodo. O IN do eFuse não aceita tensão negativa (mín. −0,3 V). R27 polariza o gate e D6 (zener 10 V) limita o Vgs, já que a entrada pode chegar a 20 V.
3. **D1 (TVS SMBJ12A) + C28/C29**: absorvem surtos curtos. O SMBJ12A não conduz até ~13 V e grampeia em ~19,9 V no pico nominal, no limite dos 20 V do eFuse; para mais folga, troque por SMBJ10A (conduz a partir de ~11 V, grampeia em ~17 V).
4. **U6 (eFuse TI TPS25200)**, conforme o datasheet (SLVSCJ0F):
   - Entrada até **20 V** (máximo absoluto).
   - Entre 5,4 V e 7,6 V na entrada, **grampeia a saída em 5,4 V** (5,25–5,55 V), abaixo dos 5,5 V máximos do E22.
   - Acima de **7,6 V** (6,8–8,45 V) **desliga a saída** (OVLO). Uma fonte de 12 V ligada por engano não passa.
   - **Limite de corrente** ~2 A com R29 = 47 kΩ 1 % (pela tabela: 40,2 kΩ ≈ 2,4 A, 56 kΩ ≈ 1,7 A). O pico da placa é ≈ 1 A (E22 transmitindo 650 mA + ESP32 + W5500).
   - Também desliga por sobretemperatura.
   - **EN**: R28 100 kΩ + D7 zener 5,6 V mantêm o EN ligado e abaixo dos 7 V máximos, mesmo com 20 V na entrada.
   - **~FAULT** (dreno aberto, pull-up R30 para 3,3 V) vai ao **GPIO 5**: nível baixo = sobrecorrente, sobretensão ou sobretemperatura.
5. Com só o USB ligado, o eFuse fica desligado (sem entrada) e não devolve tensão para o J1.

## Mapa de pinos (para o firmware)

| Função | GPIO |
|---|---|
| LoRa NSS / SCK / MOSI / MISO | 8 / 9 / 10 / 11 |
| LoRa RST / BUSY / DIO1 | 12 / 13 / 14 |
| LoRa RXEN / TXEN (chave de RF, ativo alto) | 15 / 16 |
| W5500 SCK / MISO / MOSI / CS | 47 / 48 / 41 / 42 |
| W5500 INT / RST | 40 / 39 |
| I2C SDA / SCL (OLED) | 17 / 18 |
| DS18B20 (1-Wire) | 4 |
| LED LoRa / LED status | 1 / 2 |
| Falha do eFuse (~FAULT, ativo baixo) | 5 |
| USB D- / D+ | 19 / 20 |
| UART0 TX / RX | 43 / 44 |

Os pinos do LoRa coincidem com os da Heltec V4. Mudam no firmware:
- Rádio: lib Heltec (`LoRaWan_APP.h`) → **RadioLib** `SX1262`, com `setRfSwitchPins(15, 16)` e TCXO no DIO3 (`begin(..., tcxoVoltage=1.8)`; confirmar a tensão do TCXO do E22 na bancada).
- W5500: `ETH_CS` passa de 34 para 42, `ETH_INT` para 40, `ETH_RST` para 39.
- DS18B20: GPIO 3 → GPIO 4 (o 3 é pino de strapping).
- OLED: sem pino de reset; display SSD1306 avulso no J4.

## Conferir antes de fabricar

1. **Códigos LCSC**: todos os componentes da BOM têm código, conferido no catálogo da LCSC em 2026-11-20 (fabricante, valor e encapsulamento). O estoque muda; confira na ferramenta de BOM da JLCPCB antes de pedir. Pontos de atenção nessa data:
   - **U2**: o AP63203WU-7 (saída fixa 3,3 V) estava sem estoque na LCSC e foi trocado pelo **AP63301WU-7 (C2158003)**: mesma pinagem e encapsulamento, 3 A, 500 kHz, saída ajustável. Pelo datasheet (DS42002), Vout = 0,8 V × (1 + R31/R32) = 0,8 × (1 + 75/24) = 3,30 V. A tabela de referência do fabricante para 3,3 V pede 4,7 µH (o L1 que já estava) e 2 × 22 µF na saída (C6/C7). C30 (56 pF) é o capacitor de feedforward da mesma tabela. O AP63301 não entra em PFM: consome ~0,3 mA a mais em carga leve, irrelevante numa placa ligada à rede.
   - **U1 ESP32-S3-WROOM-1-N16R8 (C2913202): só 9 unidades**. Alternativas da LCSC: N8R2 (C2913204, 8 MB flash / 2 MB PSRAM quad, mesmo footprint) ou WROOM-1U-N16R8 (C3013946, antena externa U.FL, footprint menor).
   - **U3 E22-900M30S (C411294)**: estoque não confirmado pela consulta; verifique.
   - Substituídos por falta de estoque: 18 pF → 16 pF (C1646), 10 nF → C1589, 330 Ω → C105881, 47 kΩ 1 % → C2907042, LEDs Everlight → KENTO/Guiguang. Em 2026-12-08 a JLCPCB acusou estoque zero do 10 µF 0805 Samsung C15850 (a LCSC ainda tinha); C3, C8, C12, C18 e C28 passaram para o Murata GRM21BR61H106KE43L 50 V (C440198), que perde menos capacitância com a tensão aplicada. No mesmo dia o LED amarelo KENTO KT-0603Y (C2287, D5) zerou; trocado pelo XINGLIGHT XL-1608UYC-06 (C965802), 590 nm, 2,4 V.
2. **Cristal do W5500**: Y1 é o YXC X322525MMB4SI (C70582), CL = 10 pF. Com ~4 pF de capacitância parasita, cada capacitor fica em 2 × (10 − 4) = 12 pF (C20/C21, Samsung C38523 C0G). Em 2026-12-08 substituiu o X322525MOB4SI (C9006, CL 12 pF, 16 pF nos capacitores), que a JLCPCB marcou como de processamento difícil. A referência WIZnet usa 18 pF para outro cristal.
3. **Borne J1 e RJ45** são PTH: a JLCPCB monta, mas cobra o serviço de PTH à parte. Também dá para soldar à mão.
4. **E22-900M30S** em PCBA: o módulo é caro e sensível; avalie soldar à mão.

## PCB

- **87 × 73 mm, 4 camadas, 1,6 mm**, cantos r = 2 mm, 4 furos M3 (H1–H3 nos cantos/borda de cima, H4 no centro), pensada para caixa de trilho DIN. Conectores externos (J1 5 V, J2 USB-C, J3 DS18B20, J6 RJ45) todos na borda de baixo; J4 (OLED) e J5 (UART) são headers internos.
- **Camadas**: F.Cu sinais + GND preenchido · In1 plano GND inteiro (só vias) · In2 sinais e +5V/+3V3 em trilha, sobra preenchida com +3V3 · B.Cu sinais + GND preenchido.
- **Classes de rede** (no `.kicad_pro`): Default 0,2 mm; PWR 0,5 mm (VIN, VIN_F, VIN_P, +5V, VBUS, SW); PLANO 0,3 mm (GND, +3V3); ANALOG 0,25 mm (+3V3A); USB 0,25 mm; ETH 0,25 mm. Via padrão 0,6/0,3 mm (PWR 0,8/0,4). Tudo dentro da capacidade padrão da JLCPCB para 4 camadas.
- **Áreas proibidas**: sem trilhas nem vias no F.Cu sob o E22 (o F.Cu ali é GND, manual Ebyte); sem cobre em nenhuma camada na frente da antena do ESP32 (borda de cima).
- **DRC** (2026-12-08, 87 × 73 mm): 0 erros, 0 desconexões, 0 problemas de paridade com o esquema. Restam 3 avisos aceitos: a serigrafia do U1 toca a borda (a antena fica rente à borda; a fábrica corta) e o J2 difere da biblioteca porque os pads de blindagem foram renomeados de SH para S1, o número do pino no símbolo.
- **Serigrafia**: legendas dos pinos em J1, J3, J4 e J5. 6 referências sem espaço ficam só na camada Fab: J5, Q1, R10, R16, R21, U2.

Como a placa foi gerada (KiCad Python: `/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/3.9/bin/python3`, na pasta `GatewayPCB`):

1. `gen_pcb.py`: grava as classes de rede no `.kicad_pro`, cria a placa a partir do netlist do esquema (posições na tabela `PLACE`), o contorno, as áreas proibidas, o plano GND e uma via de GND travada ao lado de cada pad GND SMD. `--sync` só atualiza campos e redes de uma placa já roteada.
2. `route.py [passes]`: roteia com o Freerouting (plugin do KiCad, sem interface), refaz os preenchimentos e salva. O resultado varia entre execuções; repita até o DRC dar 0 desconexões.
3. `silk.py`: posiciona as referências sem cobrir pads/vias e escreve as legendas.

Exportação (kicad-cli): `pcb export gerbers` com as camadas Cu/Paste/Silk/Mask/Edge.Cuts, `pcb export drill` (Excellon, mm, PTH/NPTH separados) e `pcb export pos` convertido para o CPL da JLCPCB.

### Conferir antes de pedir

- **Rotação no CPL**: a JLCPCB às vezes usa outra orientação de referência que a do KiCad, sobretudo em SOT-23, SOT-23-6, diodos, LEDs, eletrolíticos e no USB-C. Confira cada peça na prévia de montagem do site e corrija a rotação lá. Correções já aplicadas no `fab/gateway_cpl_jlcpcb.csv` (reaplicar se o CPL for exportado de novo): J1 +180°; J4 e J5 +90°; U1 com Y no centro dos pads (16,37 mm, não o centro do corpo, 12,75 mm); J1, J3, J4, J5 e J6 (THT) com X/Y no centro dos pads, porque o KiCad exporta a origem do footprint (pino 1) e a JLCPCB a trata como centro da peça.
- **Ethernet**: os pares TX/RX saem do W5500 e descem pelo B.Cu até o J6 (~30 mm). Para 10 Mbit/s (o firmware força 10M) isso basta; não houve casamento de comprimento.
- **USB**: D+/D− correm juntos no B.Cu, sem controle de impedância. Para USB 1.1 (12 Mbit/s) não é crítico.
- **E22**: o módulo fica no canto de cima à esquerda, longe do buck. O IPEX aponta para a borda de cima; deixe espaço na caixa para o pigtail.
- Abra no KiCad, rode o DRC e veja a placa em 3D antes de pedir. O roteamento automático é funcional, mas vale revisar o laço do buck (C3/C4–U2–L1–C6/C7) e o caminho da entrada J1 → U6.
