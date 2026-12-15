#!/usr/bin/env python3
"""
Envia texto, bitmaps e comandos para a impressora termica V2 pela serial.

Requer: pip install pyserial pillow

A serial da impressora e 38400 baud (use --baud 9600 se o firmware foi
compilado com BAUD 9600).

Exemplos:
  # converte uma imagem (jpg, png...) para 320x240 1 bit e grava no slot 0
  python3 enviar.py --porta COM3 --bitmap foto.jpg --slot 0

  # imagem grande "em pe": 384 pontos de largura (a cabeca inteira) e o
  # comprimento que a proporcao pedir (ate 2725 linhas = 340 mm). Imagens
  # deitadas sao giradas para o lado comprido ficar ao longo do papel.
  python3 enviar.py --porta COM3 --bitmap paisagem.jpg --grande --slot 10 --imprimir

  # escala de cinza de 2 bits (4 niveis: branco, cinza claro, cinza medio,
  # preto), com pontilhado entre os niveis
  python3 enviar.py --porta COM3 --bitmap foto.jpg --grande --cinza --slot 11 --imprimir

  # tamanho escolhido (largura multipla de 8, ate 384): 384 x 720 = 48 x 90 mm
  python3 enviar.py --porta COM3 --bitmap foto.jpg --largura 384 --altura 720 --slot 3

  # so converte, salva o .bin e uma previa .png, sem enviar
  python3 enviar.py --bitmap foto.jpg --grande --cinza --salvar foto.bin

  # texto, fonte e impressao
  python3 enviar.py --porta COM3 --fonte 2 --texto "Ola mundo" --imprimir-texto

  # densidades (largura do pulso de aquecimento), 0 = claro ... 9 = escuro:
  # texto 350..800 us (padrao 5), bitmap de 1 bit 440..872 us (padrao 9)
  python3 enviar.py --porta COM3 --densidade 5 --densidade-bitmap 9

  # pulsos da escala de cinza em us: curto,longo (padrao 560,768)
  python3 enviar.py --porta COM3 --pulsos-cinza 560,768

  # reguas de calibracao: do pulso DST (16 faixas de 152 a 872 us) e da
  # escala de cinza (niveis, misturas e degrades; grava no --slot e imprime)
  python3 enviar.py --porta COM3 --calibrar
  python3 enviar.py --porta COM3 --teste-cinza --slot 15

  # imprime um bitmap ja gravado / consulta o estado (slots 0..15)
  python3 enviar.py --porta COM3 --imprimir-slot 1
  python3 enviar.py --porta COM3 --status

Formatos aceitos em --bitmap (L x A = --largura x --altura, padrao 320x240):
  - imagens (png, jpg, bmp, ...): redimensionada para caber em L x A e
    convertida com pontilhado (dithering) para 1 bit ou, com --cinza, 4 niveis;
  - .bin com L*A/8 bytes: 1 bit por pixel (MSB = esquerda, 1 = preto);
  - .bin com L*A/4 bytes (com --cinza): 2 bits, por linha L/8 bytes do plano
    0 (pulso curto) e L/8 bytes do plano 1 (pulso longo);
  - .bin com L*A bytes: 8 bits por pixel (tons de cinza, 0 = preto);
  - .h / .c / .txt com um vetor em C (ex.: gerado pelo image2cpp) com L*A/8
    valores 0x.. no formato horizontal 1 bit por pixel.

Calibracao (regua do DST com VP = 7,36 V, papel de bobina comum):
  - areas cheias saturam em ~540 us (escurecimento maximo ~59%);
  - o xadrez 50% a 872 us escurece 46%, ou seja 0,78 do maximo: os pontos
    isolados se espalham e os meios-tons ficam escuros demais. --ganho-pontos
    0.78 (padrao) clareia a imagem antes do pontilhado de 1 bit para compensar;
  - niveis do cinza (escurecimento relativo ao preto): --niveis 0.34,0.68.
"""
import argparse
import math
import re
import sys
import time

LARGURA, ALTURA = 320, 240          # formato classico
LARGURA_MAX = 384                   # largura da cabeca
BYTES_MAX = 128 * 1024 - 256        # dados por slot (slot de 128 KB - cabecalho)
NUM_SLOTS = 16
ESC = b"\x1b"
NIVEIS_PADRAO = (0.34, 0.68)        # escurecimento dos niveis 1 e 2 (3 = 1.0)
GANHO_PADRAO = 0.78                 # escurecimento relativo do xadrez 50%


def letra_slot(slot):
    """slot 0..15 -> '0'..'9', 'A'..'F' (argumento dos comandos)"""
    if not 0 <= slot < NUM_SLOTS:
        sys.exit("slot deve ser de 0 a %d" % (NUM_SLOTS - 1))
    return "0123456789ABCDEF"[slot].encode()


def conferir_tamanho(largura, altura, bits=1):
    if largura % 8 or not 8 <= largura <= LARGURA_MAX:
        sys.exit("largura deve ser multipla de 8, de 8 a %d" % LARGURA_MAX)
    if altura < 1 or largura // 8 * altura * bits > BYTES_MAX:
        sys.exit("altura deve ser de 1 a %d para largura %d com %d bit(s)"
                 % (BYTES_MAX // (largura // 8 * bits), largura, bits))


def altura_maxima(largura, bits):
    return BYTES_MAX // (largura // 8 * bits)


# ---------------------------------------------------------------------------
# Imagem -> tons de cinza no tamanho do bitmap
# ---------------------------------------------------------------------------

def preparar_imagem(caminho, largura, altura, bits, girar=None):
    """Abre a imagem e devolve uma imagem "L" largura x altura (fundo branco).
    altura = 0: calculada pela proporcao da imagem (largura fixa).
    girar = None: automatico (lado comprido da imagem no lado comprido do
    bitmap), True/False: forca."""
    from PIL import Image, ImageOps

    im = Image.open(caminho)
    im = ImageOps.exif_transpose(im).convert("L")
    if girar is None:
        bitmap_em_pe = altura == 0 or altura > largura
        girar = (im.height > im.width) != bitmap_em_pe
    if girar:
        im = im.rotate(90, expand=True)
    if altura == 0:
        altura = max(1, round(im.height * largura / im.width))
        altura = min(altura, altura_maxima(largura, bits))
    conferir_tamanho(largura, altura, bits)
    im.thumbnail((largura, altura), Image.LANCZOS)
    fundo = Image.new("L", (largura, altura), 255)
    fundo.paste(im, ((largura - im.width) // 2, (altura - im.height) // 2))
    return fundo


def tabela_ganho(ganho):
    """Tabela (256 valores) que clareia a imagem para compensar o
    espalhamento dos pontos isolados. Modelo: escurecimento real
    E = c + k*c*(1-c), com c = fracao de pontos pretos; o xadrez 50% medido
    da E = ganho -> k = (ganho - 0.5) / 0.25. Para cada escurecimento
    desejado D resolve c."""
    k = max(0.0, (ganho - 0.5) / 0.25)
    tab = []
    for v in range(256):
        d = 1 - v / 255
        if k < 1e-6:
            c = d
        else:
            c = ((1 + k) - math.sqrt((1 + k) ** 2 - 4 * k * d)) / (2 * k)
        tab.append(round(255 * (1 - min(1.0, max(0.0, c)))))
    return tab


def para_1bit(im, inverter=False, limiar=None, ganho=GANHO_PADRAO):
    from PIL import Image, ImageOps

    if inverter:
        im = ImageOps.invert(im)
    if limiar is not None:
        bw = im.point(lambda v: 255 if v >= limiar else 0).convert("1", dither=Image.NONE)
    else:
        if ganho and ganho > 0.5:
            im = im.point(tabela_ganho(ganho))
        bw = im.convert("1")  # Floyd-Steinberg
    # no PIL "1": bit 1 = branco. Na impressora: bit 1 = ponto preto.
    dados = bytes(b ^ 0xFF for b in bw.tobytes())
    assert len(dados) == im.width * im.height // 8
    return dados


def pontilhar_niveis(im, niveis, inverter=False):
    """Floyd-Steinberg (serpentina) para 4 niveis, no espaco do escurecimento
    real de cada nivel (0, niveis[0], niveis[1], 1). Devolve lista de linhas
    com os niveis 0..3."""
    larg, alt = im.size
    px = list(im.tobytes())  # modo "L": 1 byte por pixel
    v = [0.0, niveis[0], niveis[1], 1.0]

    def escurecimento(linha):
        if inverter:
            return [p / 255 for p in linha]
        return [1 - p / 255 for p in linha]

    saida = []
    prox = [0.0] + escurecimento(px[0:larg]) + [0.0]
    for y in range(alt):
        atual = prox
        if y + 1 < alt:
            prox = [0.0] + escurecimento(px[(y + 1) * larg:(y + 2) * larg]) + [0.0]
        else:
            prox = [0.0] * (larg + 2)
        niv = [0] * larg
        direita = y % 2 == 0
        xs = range(larg) if direita else range(larg - 1, -1, -1)
        d = 1 if direita else -1
        for x in xs:
            i = x + 1
            val = atual[i]
            n = 0
            melhor = abs(val)
            for k in (1, 2, 3):
                e = abs(val - v[k])
                if e < melhor:
                    melhor, n = e, k
            niv[x] = n
            err = val - v[n]
            atual[i + d] += err * 7 / 16
            prox[i - d] += err * 3 / 16
            prox[i] += err * 5 / 16
            prox[i + d] += err * 1 / 16
        saida.append(niv)
    return saida


def empacotar_niveis(linhas):
    """niveis 0..3 -> por linha: plano 0 (bit 0, pulso curto) e plano 1
    (bit 1, pulso longo), MSB = esquerda"""
    out = bytearray()
    for niv in linhas:
        for plano in (0, 1):
            for x0 in range(0, len(niv), 8):
                b = 0
                for j in range(8):
                    if (niv[x0 + j] >> plano) & 1:
                        b |= 0x80 >> j
                out.append(b)
    return bytes(out)


def desempacotar_niveis(dados, largura, altura):
    bpl = largura // 8
    linhas = []
    for y in range(altura):
        p0 = dados[(2 * y) * bpl:(2 * y + 1) * bpl]
        p1 = dados[(2 * y + 1) * bpl:(2 * y + 2) * bpl]
        linhas.append([((p0[x >> 3] >> (7 - (x & 7))) & 1)
                       | (((p1[x >> 3] >> (7 - (x & 7))) & 1) << 1)
                       for x in range(largura)])
    return linhas


def carregar_bitmap(caminho, largura, altura, bits, inverter=False, limiar=None,
                    girar=None, ganho=GANHO_PADRAO, niveis=NIVEIS_PADRAO):
    """retorna (dados, largura, altura)"""
    from PIL import Image

    nome = caminho.lower()
    if nome.endswith((".bin", ".h", ".c", ".txt")) and altura == 0:
        sys.exit("informe --altura para arquivos .bin / vetor C")
    if nome.endswith(".bin"):
        conferir_tamanho(largura, altura, bits)
        dados = open(caminho, "rb").read()
        if len(dados) == largura * altura // 8 * bits:
            if inverter and bits == 1:
                dados = bytes(b ^ 0xFF for b in dados)
            return dados, largura, altura
        if len(dados) == largura * altura:
            im = Image.frombytes("L", (largura, altura), dados)
        else:
            sys.exit("arquivo .bin %dx%d deve ter %d (%d bit) ou %d (8 bits) bytes, tem %d"
                     % (largura, altura, largura * altura // 8 * bits, bits,
                        largura * altura, len(dados)))
    elif nome.endswith((".h", ".c", ".txt")):
        if bits != 1:
            sys.exit("vetor C so no formato de 1 bit")
        conferir_tamanho(largura, altura)
        texto = re.sub(r"//[^\n]*|/\*.*?\*/", "", open(caminho).read(), flags=re.S)
        valores = [int(v, 16) for v in re.findall(r"0x([0-9a-fA-F]{1,2})\b", texto)]
        if len(valores) != largura * altura // 8:
            sys.exit("o vetor deve ter %d bytes, tem %d" % (largura * altura // 8, len(valores)))
        dados = bytes(valores)
        return (bytes(b ^ 0xFF for b in dados) if inverter else dados), largura, altura
    else:
        im = preparar_imagem(caminho, largura, altura, bits, girar)
        largura, altura = im.size

    if bits == 2:
        return empacotar_niveis(pontilhar_niveis(im, niveis, inverter)), largura, altura
    return para_1bit(im, inverter, limiar, ganho), largura, altura


def salvar_previa(dados, largura, altura, bits, caminho_png, niveis=NIVEIS_PADRAO):
    """previa .png (nivel 3 = preto, niveis 1 e 2 = cinzas proporcionais)"""
    from PIL import Image
    if bits == 1:
        im = Image.frombytes("1", (largura, altura), bytes(b ^ 0xFF for b in dados))
    else:
        v = [0.0, niveis[0], niveis[1], 1.0]
        tons = [round(255 * (1 - v[n])) for n in range(4)]
        linhas = desempacotar_niveis(dados, largura, altura)
        im = Image.new("L", (largura, altura))
        im.putdata([tons[n] for linha in linhas for n in linha])
    im.save(caminho_png)


# ---------------------------------------------------------------------------
# Regua de cinza
# ---------------------------------------------------------------------------

def regua_cinza(niveis=NIVEIS_PADRAO):
    """Imagem de teste 384 x N em 2 bits: os niveis 1, 2 e 3 cheios, as
    misturas 50% entre niveis vizinhos (o que o pontilhado faz) e dois
    degrades, um em 4 niveis e outro so com preto/branco."""
    from PIL import Image, ImageDraw, ImageFont

    try:
        fonte = ImageFont.load_default(size=14)
    except TypeError:
        fonte = ImageFont.load_default()

    L = LARGURA_MAX
    linhas = []

    def rotulo(texto):
        im = Image.new("L", (L, 18), 255)
        ImageDraw.Draw(im).text((8, 1), texto, fill=0, font=fonte)
        px = list(im.tobytes())  # modo "L": 1 byte por pixel
        for y in range(18):
            linhas.append([3 if px[y * L + x] < 128 else 0 for x in range(L)])

    def branco(n):
        for _ in range(n):
            linhas.append([0] * L)

    def barra(a, b, n=32):
        for y in range(n):
            linhas.append([0] * 32 + [(a if (x + y) % 2 == 0 else b)
                                      for x in range(32, L - 32)] + [0] * 32)

    rotulo("Regua de cinza (2 bits)")
    branco(8)
    for txt, a, b in (("nivel 1 - pulso curto", 1, 1),
                      ("nivel 2 - pulso longo", 2, 2),
                      ("nivel 3 - os dois (preto)", 3, 3),
                      ("mistura 0/1", 0, 1),
                      ("mistura 1/2", 1, 2),
                      ("mistura 2/3", 2, 3)):
        rotulo(txt)
        barra(a, b)
        branco(8)

    degrade = Image.new("L", (L - 64, 64))
    degrade.putdata([round(255 * (1 - x / (L - 65))) for _ in range(64) for x in range(L - 64)])
    for txt, nv in (("degrade 4 niveis", niveis), ("degrade 1 bit (so preto)", (2.0, 2.0))):
        rotulo(txt)
        for niv in pontilhar_niveis(degrade, nv):
            linhas.append([0] * 32 + niv + [0] * 32)
        branco(8)
    branco(16)
    return empacotar_niveis(linhas), L, len(linhas)


# ---------------------------------------------------------------------------
# Serial
# ---------------------------------------------------------------------------

class Impressora:
    def __init__(self, porta, baud=38400):
        import serial
        self.s = serial.Serial(porta, baud, timeout=0.2, xonxoff=True)
        time.sleep(0.1)
        self.s.reset_input_buffer()

    def ler_linha(self, timeout):
        fim = time.time() + timeout
        linha = b""
        while time.time() < fim:
            c = self.s.read(1)
            if not c:
                continue
            if c in (b"\x11", b"\x13"):
                continue
            if c == b"\n":
                return linha.decode(errors="replace").strip()
            linha += c
        return None

    def esperar(self, palavras, timeout):
        fim = time.time() + timeout
        while time.time() < fim:
            linha = self.ler_linha(fim - time.time())
            if linha is None:
                break
            if linha:
                print("<", linha)
            for p in palavras:
                if linha.startswith(p):
                    return linha
        return None

    def enviar_bitmap(self, dados, largura, altura, bits, slot):
        # ESC 'G' (1 bit) ou 'Q' (cinza) slot largura(2 bytes) altura(2 bytes)
        cmd = b"Q" if bits == 2 else b"G"
        self.s.write(ESC + cmd + letra_slot(slot)
                     + bytes([largura & 0xFF, largura >> 8, altura & 0xFF, altura >> 8]))
        r = self.esperar(["PRONTO", "ERRO"], 15)
        if not r or not r.startswith("PRONTO"):
            sys.exit("a impressora nao respondeu PRONTO")
        enviado = 0
        bloco = 64
        inicio = time.time()
        while enviado < len(dados):
            self.s.write(dados[enviado:enviado + bloco])
            enviado += bloco
            print("\r  enviando %3d%%" % (min(enviado, len(dados)) * 100 // len(dados)),
                  end="", flush=True)
        self.s.flush()
        print("  (%.1f s)" % (time.time() - inicio))
        r = self.esperar(["OK", "ERRO"], 10)
        if not r or not r.startswith("OK"):
            sys.exit("falha ao gravar o bitmap")

    def comando(self, cmd, esperar=("OK", "ERRO"), timeout=5):
        self.s.write(ESC + cmd)
        return self.esperar(list(esperar), timeout)

    def texto(self, t):
        t = t.replace("\\n", "\n")
        self.s.write(t.encode("utf-8") + b"\r")
        time.sleep(len(t) / 3600 + 0.2)


def lista_numeros(texto, n, nome):
    try:
        v = [float(x) for x in texto.split(",")]
    except ValueError:
        v = []
    if len(v) != n:
        sys.exit("%s: informe %d numeros separados por virgula" % (nome, n))
    return v


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--porta", help="porta serial (COM3, /dev/ttyUSB0...)")
    ap.add_argument("--baud", type=int, default=38400, help="velocidade da serial (38400)")
    ap.add_argument("--bitmap", help="imagem / .bin / vetor C a enviar")
    ap.add_argument("--slot", type=int, default=0, help="slot da memoria (0..15)")
    ap.add_argument("--largura", type=int, default=LARGURA,
                    help="largura do bitmap, multipla de 8, ate 384 (padrao 320)")
    ap.add_argument("--altura", type=int,
                    help="altura do bitmap em linhas (padrao 240; 0 = pela proporcao)")
    ap.add_argument("--grande", action="store_true",
                    help="bitmap grande em pe: largura 384, altura pela proporcao")
    ap.add_argument("--cinza", action="store_true",
                    help="escala de cinza de 2 bits (4 niveis) com pontilhado")
    ap.add_argument("--niveis", default="%g,%g" % NIVEIS_PADRAO,
                    help="escurecimento dos niveis 1 e 2 em relacao ao preto (0.34,0.68)")
    ap.add_argument("--ganho-pontos", type=float, default=GANHO_PADRAO,
                    help="escurecimento relativo do xadrez 50%% para compensar o "
                         "espalhamento dos pontos no modo 1 bit (0.78; 0 = desliga)")
    ap.add_argument("--imprimir", action="store_true", help="imprime o bitmap depois de enviar")
    ap.add_argument("--imprimir-slot", type=int, help="imprime um bitmap ja gravado")
    ap.add_argument("--inverter", action="store_true", help="inverte preto e branco")
    ap.add_argument("--limiar", type=int, help="usa limiar fixo (0..255) em vez de pontilhado")
    ap.add_argument("--girar", action="store_true", help="forca girar a imagem 90 graus")
    ap.add_argument("--nao-girar", action="store_true", help="nunca gira a imagem")
    ap.add_argument("--salvar", help="salva o bitmap convertido (.bin) e uma previa (.png)")
    ap.add_argument("--texto", help="texto a enviar (use \\n para quebrar linha)")
    ap.add_argument("--fonte", type=int, help="seleciona a fonte (0..3)")
    ap.add_argument("--densidade", type=int,
                    help="densidade do texto: 0 (350 us) a 9 (800 us), padrao 5")
    ap.add_argument("--densidade-bitmap", type=int,
                    help="densidade do bitmap de 1 bit: 0 (440 us) a 9 (872 us), padrao 9")
    ap.add_argument("--pulsos-cinza",
                    help="pulsos do cinza em us, curto,longo (padrao 560,768; 152 a 896)")
    ap.add_argument("--imprimir-texto", action="store_true")
    ap.add_argument("--calibrar", action="store_true",
                    help="imprime a regua de calibracao do pulso DST (152 a 872 us)")
    ap.add_argument("--teste-cinza", action="store_true",
                    help="grava a regua de cinza no --slot e imprime")
    ap.add_argument("--status", action="store_true")
    a = ap.parse_args()

    niveis = tuple(lista_numeros(a.niveis, 2, "--niveis"))
    if not 0 < niveis[0] < niveis[1] < 1:
        sys.exit("--niveis: use 0 < nivel1 < nivel2 < 1")

    bitmaps = []          # (dados, largura, altura, bits)
    if a.bitmap:
        bits = 2 if a.cinza else 1
        largura = LARGURA_MAX if a.grande else a.largura
        altura = a.altura if a.altura is not None else (0 if a.grande else ALTURA)
        girar = True if a.girar else (False if a.nao_girar else None)
        dados, largura, altura = carregar_bitmap(a.bitmap, largura, altura, bits,
                                                 a.inverter, a.limiar, girar,
                                                 a.ganho_pontos, niveis)
        bitmaps.append((dados, largura, altura, bits))
    if a.teste_cinza:
        dados, largura, altura = regua_cinza(niveis)
        bitmaps.append((dados, largura, altura, 2))

    for dados, largura, altura, bits in bitmaps:
        print("bitmap %dx%d, %s (%d bytes, %.0f x %.0f mm)"
              % (largura, altura, "cinza 2 bits" if bits == 2 else "1 bit",
                 len(dados), largura / 8, altura / 8))
        if a.salvar:
            open(a.salvar, "wb").write(dados)
            previa = re.sub(r"\.bin$", "", a.salvar) + ".png"
            salvar_previa(dados, largura, altura, bits, previa, niveis)
            print("salvo %s e %s" % (a.salvar, previa))

    if not a.porta:
        if not a.salvar:
            ap.error("informe --porta (ou --salvar para so converter)")
        return

    imp = Impressora(a.porta, a.baud)
    if a.fonte is not None:
        imp.comando(b"F" + str(a.fonte).encode())
    if a.densidade is not None:
        imp.comando(b"D" + str(a.densidade).encode())
    if a.densidade_bitmap is not None:
        imp.comando(b"E" + str(a.densidade_bitmap).encode())
    if a.pulsos_cinza:
        curto, longo = (int(v) for v in lista_numeros(a.pulsos_cinza, 2, "--pulsos-cinza"))
        imp.comando(b"K" + b"%03d%03d" % (curto, longo))
    if a.texto:
        imp.texto(a.texto)
    for dados, largura, altura, bits in bitmaps:
        imp.enviar_bitmap(dados, largura, altura, bits, a.slot)
        if a.imprimir or a.teste_cinza:
            imp.comando(b"P" + letra_slot(a.slot), timeout=180)
    if a.imprimir_slot is not None:
        imp.comando(b"P" + letra_slot(a.imprimir_slot), timeout=180)
    if a.calibrar:
        imp.comando(b"C", timeout=120)
    if a.imprimir_texto:
        imp.comando(b"T", timeout=120)
    if a.status:
        imp.comando(b"S", esperar=("FONTE",))


if __name__ == "__main__":
    main()
