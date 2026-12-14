#!/usr/bin/env python3
"""
Envia texto, bitmaps e comandos para a impressora termica V2 pela serial.

Requer: pip install pyserial pillow

A serial da impressora agora e 38400 baud (use --baud 9600 se o firmware
foi compilado com BAUD 9600).

Exemplos:
  # converte uma imagem (jpg, png...) para 320x240 1 bit e grava no slot 0
  python3 enviar.py --porta COM3 --bitmap foto.jpg --slot 0

  # imagem grande "em pe": 384 pontos de largura (a cabeca inteira) e o
  # comprimento que a proporcao pedir (ate 2725 linhas = 340 mm). Imagens
  # deitadas sao giradas para o lado comprido ficar ao longo do papel.
  python3 enviar.py --porta COM3 --bitmap paisagem.jpg --grande --slot 10 --imprimir

  # tamanho escolhido (largura multipla de 8, ate 384): 384 x 720 = 48 x 90 mm
  python3 enviar.py --porta COM3 --bitmap foto.jpg --largura 384 --altura 720 --slot 3

  # regua de calibracao do pulso DST (16 faixas de 152 a 872 us)
  python3 enviar.py --porta COM3 --calibrar

  # grava e ja imprime
  python3 enviar.py --porta /dev/ttyUSB0 --bitmap logo.png --slot 1 --imprimir

  # so converte, salva o .bin (9600 bytes) e uma previa .png, sem enviar
  python3 enviar.py --bitmap foto.jpg --salvar foto.bin

  # texto, fonte e impressao
  python3 enviar.py --porta COM3 --fonte 2 --texto "Ola mundo" --imprimir-texto

  # densidade (largura do pulso de aquecimento): 0 = claro ... 9 = escuro
  python3 enviar.py --porta COM3 --densidade 6 --imprimir-texto

  # imprime um bitmap ja gravado / consulta o estado (slots 0..15)
  python3 enviar.py --porta COM3 --imprimir-slot 1
  python3 enviar.py --porta COM3 --status

Formatos aceitos em --bitmap (L x A = --largura x --altura, padrao 320x240):
  - imagens (png, jpg, bmp, ...): redimensionada para caber em L x A,
    convertida para preto e branco com pontilhado (dithering);
  - .bin com L*A/8 bytes: 1 bit por pixel (MSB = esquerda, 1 = preto);
  - .bin com L*A bytes: 8 bits por pixel (tons de cinza, 0 = preto);
  - .h / .c / .txt com um vetor em C (ex.: gerado pelo image2cpp) com L*A/8
    valores 0x.. no formato horizontal 1 bit por pixel.
"""
import argparse
import re
import sys
import time

LARGURA, ALTURA = 320, 240          # formato classico
LARGURA_MAX = 384                   # largura da cabeca
BYTES_MAX = 128 * 1024 - 256        # dados por slot (slot de 128 KB - cabecalho)
NUM_SLOTS = 16
ESC = b"\x1b"


def letra_slot(slot):
    """slot 0..15 -> '0'..'9', 'A'..'F' (argumento dos comandos)"""
    if not 0 <= slot < NUM_SLOTS:
        sys.exit("slot deve ser de 0 a %d" % (NUM_SLOTS - 1))
    return "0123456789ABCDEF"[slot].encode()


def conferir_tamanho(largura, altura):
    if largura % 8 or not 8 <= largura <= LARGURA_MAX:
        sys.exit("largura deve ser multipla de 8, de 8 a %d" % LARGURA_MAX)
    if altura < 1 or largura // 8 * altura > BYTES_MAX:
        sys.exit("altura deve ser de 1 a %d para largura %d"
                 % (BYTES_MAX // (largura // 8), largura))


def imagem_para_bytes(caminho, largura, altura, inverter=False, limiar=None,
                      girar=None):
    """altura = 0: calculada pela proporcao da imagem (largura fixa).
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
        altura = min(altura, BYTES_MAX // (largura // 8))
    conferir_tamanho(largura, altura)
    im.thumbnail((largura, altura), Image.LANCZOS)
    fundo = Image.new("L", (largura, altura), 255)
    fundo.paste(im, ((largura - im.width) // 2, (altura - im.height) // 2))
    return cinza_para_bytes(fundo, inverter, limiar), largura, altura


def cinza_para_bytes(im, inverter=False, limiar=None):
    from PIL import Image, ImageOps

    if inverter:
        im = ImageOps.invert(im)
    if limiar is None:
        bw = im.convert("1")  # Floyd-Steinberg
    else:
        bw = im.point(lambda v: 255 if v >= limiar else 0).convert("1", dither=Image.NONE)
    # no PIL "1": bit 1 = branco. Na impressora: bit 1 = ponto preto.
    dados = bytes(b ^ 0xFF for b in bw.tobytes())
    assert len(dados) == im.width * im.height // 8
    return dados


def carregar_bitmap(caminho, largura, altura, inverter=False, limiar=None, girar=None):
    """retorna (dados, largura, altura)"""
    nome = caminho.lower()
    if nome.endswith((".bin", ".h", ".c", ".txt")) and altura == 0:
        sys.exit("informe --altura para arquivos .bin / vetor C")
    tamanho = largura * altura // 8
    if nome.endswith(".bin"):
        conferir_tamanho(largura, altura)
        dados = open(caminho, "rb").read()
        if len(dados) == tamanho:
            return (bytes(b ^ 0xFF for b in dados) if inverter else dados), largura, altura
        if len(dados) == largura * altura:
            from PIL import Image
            return cinza_para_bytes(Image.frombytes("L", (largura, altura), dados),
                                    inverter, limiar), largura, altura
        sys.exit("arquivo .bin %dx%d deve ter %d (1 bit) ou %d (8 bits) bytes, tem %d"
                 % (largura, altura, tamanho, largura * altura, len(dados)))
    if nome.endswith((".h", ".c", ".txt")):
        conferir_tamanho(largura, altura)
        texto = re.sub(r"//[^\n]*|/\*.*?\*/", "", open(caminho).read(), flags=re.S)
        valores = [int(v, 16) for v in re.findall(r"0x([0-9a-fA-F]{1,2})\b", texto)]
        if len(valores) != tamanho:
            sys.exit("o vetor deve ter %d bytes, tem %d" % (tamanho, len(valores)))
        dados = bytes(valores)
        return (bytes(b ^ 0xFF for b in dados) if inverter else dados), largura, altura
    return imagem_para_bytes(caminho, largura, altura, inverter, limiar, girar)


def salvar_previa(dados, largura, altura, caminho_png):
    from PIL import Image
    im = Image.frombytes("1", (largura, altura), bytes(b ^ 0xFF for b in dados))
    im.save(caminho_png)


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

    def enviar_bitmap(self, dados, largura, altura, slot):
        # ESC 'G' slot largura(2 bytes) altura(2 bytes), LSB primeiro
        self.s.write(ESC + b"G" + letra_slot(slot)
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
        time.sleep(len(t) / 900 + 0.2)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--porta", help="porta serial (COM3, /dev/ttyUSB0...)")
    ap.add_argument("--bitmap", help="imagem / .bin / vetor C a enviar")
    ap.add_argument("--slot", type=int, default=0, help="slot da memoria (0..15)")
    ap.add_argument("--largura", type=int, default=LARGURA,
                    help="largura do bitmap, multipla de 8, ate 384 (padrao 320)")
    ap.add_argument("--altura", type=int,
                    help="altura do bitmap em linhas (padrao 240; 0 = pela proporcao)")
    ap.add_argument("--grande", action="store_true",
                    help="bitmap grande em pe: largura 384, altura pela proporcao")
    ap.add_argument("--baud", type=int, default=38400, help="velocidade da serial (38400)")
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
                    help="largura do pulso: 0 (350 us, claro) a 9 (800 us, escuro), padrao 5")
    ap.add_argument("--imprimir-texto", action="store_true")
    ap.add_argument("--calibrar", action="store_true",
                    help="imprime a regua de calibracao do pulso DST (152 a 872 us)")
    ap.add_argument("--status", action="store_true")
    a = ap.parse_args()

    dados = None
    if a.bitmap:
        largura = LARGURA_MAX if a.grande else a.largura
        altura = a.altura if a.altura is not None else (0 if a.grande else ALTURA)
        girar = True if a.girar else (False if a.nao_girar else None)
        dados, largura, altura = carregar_bitmap(a.bitmap, largura, altura,
                                                 a.inverter, a.limiar, girar)
        print("bitmap %dx%d (%d bytes, %.0f x %.0f mm)"
              % (largura, altura, len(dados), largura / 8, altura / 8))
        if a.salvar:
            open(a.salvar, "wb").write(dados)
            previa = re.sub(r"\.bin$", "", a.salvar) + ".png"
            salvar_previa(dados, largura, altura, previa)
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
    if a.texto:
        imp.texto(a.texto)
    if dados is not None:
        imp.enviar_bitmap(dados, largura, altura, a.slot)
        if a.imprimir:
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
