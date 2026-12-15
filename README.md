# impressora_termica
<h1>Impressora térmica  com atmega328p e cabeça térmica LTP02-245.</h1>

Para fazer uma impressão deve ser enviado o texto por meio da porta serial com o comando CR (13) "\r" ao final da frase, ao apertar o botão o texto é impresso e é retornado pela serial o texto recebido.

Tensão comunicação 3,3V
BAUD = 9600
Tensão máxima da cabeça térmica (VP) 8V.
Clock interno 8 Mhz

Código e esquema ainda em fase de desenvolvimento.

Versão 1
<img width="1949" height="1981" alt="Versão 1" src="https://github.com/user-attachments/assets/d2e6456f-f486-4e7d-9f64-287764aa1da3" />

Video impresão de texto: https://youtube.com/shorts/1QFV2fXhjIA?feature=share

Atualização futura, impressão de imagem: https://youtube.com/shorts/7ARQ239Vu7w?feature=share

Versão 2

### Vídeos da versão 2

[![Impressora térmica V2 no YouTube](https://img.youtube.com/vi/yw04vNc1STY/hqdefault.jpg)](https://youtu.be/yw04vNc1STY)

- Vídeo completo (apresentação e funcionamento): https://youtu.be/yw04vNc1STY
- Shorts: https://youtube.com/shorts/7WIhwuJLMO8

<img width="4160" height="3120" alt="Versão 2" src="https://github.com/user-attachments/assets/fd3a9a09-96c1-4e6e-9e8e-ab20bfaf2698" />
<img width="4160" height="3120" alt="Versão 2" src="https://github.com/user-attachments/assets/09d7b933-807f-4980-a1aa-9955c01f84ba" />

O controle da cabeça térmica funciona da mesma forma entre a versão 1 e 2, na versão 2 foi adicionado um conversor buck para fazer a alimentação da cabeça térmica e uma memória para guardas alguns bitmaps.

## Firmware da versão 2

Novas funções: display OLED SSD1306 128x64 (I2C) com menu, seleção de fonte, impressão de bitmap 320x240 gravado na memória SPI 25Q16 (W25Q16) e pré-visualização de texto e bitmap no display.

### Arquivos

| Arquivo | Conteúdo |
|---|---|
| `main.c` | motor de impressão, menu, protocolo serial, recepção de bitmap |
| `hw.h` | pinos da V2 (conforme `esquema_v2.pdf`) e tamanhos (bitmap, slots) |
| `spi_flash.c/.h` | SPI compartilhado e driver da memória W25Q16 |
| `oled.c/.h` | driver do SSD1306 sem framebuffer (a RAM do ATmega328 é pequena) |
| `font.h` | fontes de impressão e tabela `fontes[]` usada no menu |
| `tools/enviar.py` | envia texto, comandos e imagens pela serial (converte jpg/png para bitmap) |
| `tools/web/index.html` | a mesma coisa pelo navegador (Web Serial), sem instalar nada |
| `tools/gerar_fonte.py` | gera novas fontes no formato do `font.h` |
| `teste/` | simulador no PC: roda o firmware com memória, cabeça e display simulados |

No MPLAB X, adicione `spi_flash.c` e `oled.c` ao projeto junto com o `main.c`. Também dá para compilar com `make` (avr-gcc). Ocupa cerca de 24,7 KB de flash e 1,4 KB de RAM.

### Uso pelo botão (com display)

- **Clique curto:** próxima opção.
- **Clique longo (> 0,7 s):** seleciona a opção.

Opções do menu:

- **Imprimir texto**
- **Fonte:** troca a fonte. A escolha fica salva na EEPROM.
- **Ver texto:** pré-visualização. Clique curto vai para a próxima tela, clique longo volta ao menu.
- **Imprimir bitmap**
- **Slot:** troca o slot da memória (0 a 15). Mostra o tamanho do bitmap gravado, por exemplo `Slot 10 384x720`. Um `c` no fim indica bitmap em escala de cinza.
- **Ver bitmap:** imagens compridas aparecem em várias telas. Clique curto vai para a próxima tela, clique longo volta ao menu.
- **Receber bitmap:** espera um bitmap 320x240 (9600 bytes) pela serial. Para outros tamanhos, use o `enviar.py` (comando ESC `G`).
- **Dens. texto:** largura do pulso de aquecimento no texto, de 0 (350 µs, claro) a 9 (800 µs, escuro). O padrão é 5 (600 µs).
- **Dens. bitmap:** pulso dos bitmaps de 1 bit, de 0 (440 µs) a 9 (872 µs). O padrão é 9, porque os pontos isolados do pontilhado precisam de pulso longo (veja "Calibração" abaixo).

As duas densidades ficam salvas na EEPROM.
- **Calibrar DST:** imprime a régua de calibração (veja abaixo).
- **Avançar papel**

Durante a impressão, um clique longo cancela. Sem display, o botão funciona como na V1 e imprime o texto.

### Fontes

| Nº | Nome | Tamanho | Caracteres por linha |
|---|---|---|---|
| 0 | Consolas | 16x32 | 24 |
| 1 | Terminus | 16x32 | 24 |
| 2 | Pequena (Terminus) | 8x16 | 48 |
| 3 | Grande (Consolas 2x) | 32x64 | 12 |

O texto quebra a linha entre palavras e aceita `\n`. Letras acentuadas (UTF-8) são impressas sem acento. Para adicionar uma fonte, veja o comentário no início do `font.h`.

### Bitmap

- **Formato:** 1 bit por pixel (8 pixels por byte), linha a linha, MSB = pixel da esquerda, 1 = ponto preto. É o formato "horizontal" do image2cpp.
- **Tamanhos:**
  - largura múltipla de 8, de 8 a 384 pontos (384 = cabeça inteira, 48 mm);
  - comprimento até 2725 linhas (8 linhas por mm, ~340 mm);
  - o clássico é 320x240 (9600 bytes, 40 x 30 mm);
  - imagem grande "em pé": 384x720 = 34560 bytes, 48 x 90 mm;
  - imagens mais estreitas que a cabeça são centralizadas.
- **Slots:** 16 slots de 128 KB na memória de 2 MB. A primeira página (256 bytes) de cada slot guarda o cabeçalho com largura e altura, e os dados vêm em seguida. Bitmaps gravados com o firmware anterior (slots de 12 KB) precisam ser enviados de novo.
- **Recepção:** os dados chegam pela UART num buffer circular de 512 bytes na RAM e são gravados na memória de 256 em 256 bytes (uma página). O tráfego da UART é controlado com XON/XOFF.
- **Impressão:** cada linha é lida da memória e enviada à cabeça centralizada. Um 384x720 leva cerca de 3 s se for claro e até ~15 s se for escuro, por causa da divisão em partes.
- **SPI compartilhado:** a memória e a cabeça usam o mesmo SPI. Durante a impressão o SPI só é usado dentro da interrupção do Timer0, e o /CS da memória fica em nível alto quando os dados vão para a cabeça.
- **Limite de pontos:** linhas com mais de 45 pontos (limite do datasheet) são impressas em partes, com o motor parado. O valor pode ser ajustado em `MAX_PONTOS` no `main.c`.

```
pip install pyserial pillow
python3 tools/enviar.py --porta COM3 --bitmap foto.jpg --slot 0 --imprimir
python3 tools/enviar.py --porta COM3 --bitmap paisagem.jpg --grande --slot 10 --imprimir
python3 tools/enviar.py --porta COM3 --bitmap foto.jpg --largura 384 --altura 720 --slot 3
python3 tools/enviar.py --porta COM3 --fonte 2 --texto "Ola mundo" --imprimir-texto
```

Com `--grande` a imagem fica com 384 de largura e o comprimento que a proporção pedir. Imagens deitadas são giradas para o lado comprido ficar ao longo do papel (`--nao-girar` evita isso). `--salvar x.bin` converte sem enviar e gera uma prévia `x.png`.

### Página web (Web Serial)

`tools/web/index.html` faz o mesmo que o `enviar.py`, direto no navegador e sem instalar Python. É um arquivo único, sem dependências:

- **Imagem:** arraste, escolha ou cole uma imagem; tamanho grande (384 de largura), clássico 320x240 ou personalizado. Converte para 1 bit (com compensação dos pontos) ou para cinza de 2 bits, com prévia na hora, envia para um slot e imprime. Também aceita .bin e vetor C, baixa o .bin e a prévia .png, e gera a régua de cinza.
- **Texto:** escolha da fonte, envio e impressão.
- **Impressora:** densidades, pulsos do cinza, imprimir ou ver um slot no display, régua do DST e leitura do estado, com o mapa dos 16 slots.

Funciona no Chrome, no Edge e no Opera do computador. O Firefox e o Safari não têm a Web Serial. A página precisa ser aberta por `https://` (por exemplo, pelo GitHub Pages do repositório) ou por `localhost`:

```
cd tools/web
python3 -m http.server 8000
```

e abra `http://localhost:8000`. O controle de fluxo XON/XOFF é feito pela própria página, que limita os bytes em trânsito para respeitar o buffer de 512 bytes do firmware.

### Escala de cinza (2 bits)

Cada ponto pode ter 4 níveis: branco, cinza claro, cinza médio e preto.

Cada linha de pontos da cabeça é formada por duas meias-linhas (o datasheet dá 16 linhas/mm na vertical), e cada meia-linha recebe o seu pulso DST. No modo cinza, a primeira meia-linha recebe o **pulso curto** e a segunda o **pulso longo**:

| Nível | Pulsos | Escurecimento medido (7,36 V) |
|---|---|---|
| 0 | nenhum | branco |
| 1 | só o curto (448 µs) | ~20% |
| 2 | só o longo (576 µs) | ~33% |
| 3 | os dois | ~46% (preto) |

Os valores padrão (448/576 µs) vieram de duas réguas de cinza (`--teste-cinza`), impressas com 560/768 e 400/640 µs. Nesse papel a faixa útil de um pulso só é estreita. Um curto mais fraco faz os pontos isolados sumirem. Um longo mais forte deixa o nível 2 quase igual ao preto. Numa foto, o cinza sai parecido com o modo de 1 bit, porém mais suave, com menos grão nos tons médios. Com um papel de melhor qualidade, vale imprimir a régua de novo e ajustar `--pulsos-cinza` e `--niveis`.

- **Velocidade:** igual à do bitmap de 1 bit, porque os dois pulsos já existiam em cada linha.
- **Formato:** por linha, largura/8 bytes do plano 0 (pulso curto) e largura/8 bytes do plano 1 (pulso longo). Ocupa o dobro de um bitmap de 1 bit; um 384x720 tem 69 KB.
- **Pulsos:** ajustáveis pelo ESC `K` (`--pulsos-cinza` no `enviar.py`) e salvos na EEPROM.
- **Prévia no display:** mostra os níveis 2 e 3.

```
python3 tools/enviar.py --porta COM3 --bitmap foto.jpg --grande --cinza --slot 11 --imprimir
python3 tools/enviar.py --porta COM3 --teste-cinza --slot 15
python3 tools/enviar.py --porta COM3 --pulsos-cinza 448,576
```

O `--cinza` faz pontilhado (Floyd-Steinberg) entre os 4 níveis, usando o escurecimento real de cada nível (`--niveis 0.40,0.70`, relativo ao preto).

O `--teste-cinza` grava e imprime a régua de cinza:

- os níveis 1, 2 e 3 cheios;
- as misturas 0/1, 1/2 e 2/3 em xadrez, que é o que o pontilhado produz;
- um degradê em 4 níveis e o mesmo degradê só em preto e branco, para comparar.

### Régua de calibração do DST

Mede como o seu papel responde à largura do pulso de aquecimento. É a base para decidir se vale a pena a escala de cinza.

```
python3 tools/enviar.py --porta COM3 --calibrar
```

Também dá pelo menu, em **Calibrar DST**, ou com ESC `C`. São impressas 16 faixas, com pulso de 152 a 872 µs em passos de 48 µs. Cada faixa tem:

- o rótulo com o pulso, impresso com a densidade normal;
- uma barra sólida;
- uma barra xadrez 50%, com o mesmo pulso.

No título sai também a leitura do termistor (`ADC=`; quanto maior, mais fria a cabeça).

A régua tem cerca de 100 mm. Fotografe ou escaneie com luz uniforme e veja:

- a partir de qual pulso a barra começa a marcar;
- onde ela satura (para de escurecer);
- quantos tons diferentes aparecem entre esses dois pontos.

Resultado com o papel de bobina comum e VP = 7,36 V:

- A barra sólida marca a partir de ~220 µs e satura em ~540 µs. O escurecimento máximo fica em ~59%, com pontinhos brancos; com 6,8 V era igual, então o limite é o papel.
- O xadrez 50% (pontos isolados) continua escurecendo até 872 µs e chega a 46%, ou 0,78 do preto. Por isso:
  - a densidade de bitmap padrão é 9 (872 µs);
  - no modo 1 bit, o `enviar.py` clareia a imagem antes do pontilhado para compensar o espalhamento dos pontos (`--ganho-pontos 0.78`; `0` desliga).
- Com 6,8 V o xadrez a 872 µs chegava só a 37%. Vale manter o VP em ~7,4 V (o máximo do datasheet é 8 V).

### Protocolo serial (38400 8N1, ESC = 0x1B)

A velocidade passou de 9600 para 38400 baud, para os bitmaps grandes chegarem mais rápido (34,5 KB em ~9 s). Configure o RealTerm com 38400. Para voltar a 9600, troque `BAUD` no `main.c` e use `--baud 9600` no `enviar.py`.

O slot n vai de `0` a `9` e de `A` a `F` (slots 10 a 15).

| Comando | Função |
|---|---|
| `texto` + CR | guarda o texto (igual à V1), até 480 caracteres |
| ESC `T` | imprime o texto |
| ESC `F` n | seleciona a fonte n (`0`..`3`) |
| ESC `B` n | recebe bitmap 320x240 no slot n: responde `PRONTO`, recebe 9600 bytes, responde `OK` |
| ESC `G` n LL LH AL AH | recebe bitmap de qualquer tamanho no slot n. Largura = LL + 256·LH e altura = AL + 256·AH (bytes binários). Responde `PRONTO`, recebe largura/8 × altura bytes, responde `OK` (ou `ERRO tamanho`) |
| ESC `Q` n LL LH AL AH | igual ao ESC `G`, mas em escala de cinza de 2 bits: recebe largura/8 × altura × 2 bytes |
| ESC `P` n | imprime o bitmap do slot n |
| ESC `V` n | mostra o bitmap do slot n no display |
| ESC `D` n | densidade do texto n (`0`..`9`): pulso DST de 350 a 800 µs |
| ESC `E` n | densidade do bitmap de 1 bit n (`0`..`9`): pulso de 440 a 872 µs |
| ESC `K` cccLLL | pulsos do cinza em µs, 3 dígitos cada: curto e longo (ex.: ESC `K448576`), de 152 a 896 µs |
| ESC `C` | imprime a régua de calibração do DST |
| ESC `S` | responde `FONTE=f SLOT=s SLOTS=0000000000000000 DENSIDADE=d DST=...us DENS_BMP=e DST_BMP=...us CINZA=curto/longous`. Em `SLOTS`, 1 = bitmap de 1 bit e 2 = cinza |

As impressões respondem `OK`, `CANCELADO`, `ERRO sem papel` ou `ERRO temperatura`.

### Diferenças de hardware tratadas no código

- **Buck:** EN_BUCK (PD3) em nível alto desliga o conversor buck. O firmware só liga o buck durante a impressão.
- **Fim da impressão:** o DST é desconectado do timer e mantido em nível baixo, e as fases do motor são desligadas.
- **Sensor de papel:** usa borda de descida (na V1 era nível baixo, o que travava o programa sem papel).

### Simulador

`sh teste/rodar.sh` compila o `main.c` real no PC com o hardware simulado e confere os resultados:

- texto nas 4 fontes;
- recepção de bitmap com XON/XOFF (320x240 pelo ESC `B` e 384x720 pelo ESC `G`);
- bitmap impresso igual ao enviado, prévia em várias telas e rejeição de tamanho inválido;
- régua de calibração com a largura de pulso certa em cada faixa;
- bitmap em cinza impresso igual ao enviado, com 1 pulso por meia-linha: curto no plano 0, longo no plano 1;
- densidades de texto e de bitmap separadas e comandos ESC `E` e ESC `K`;
- limite de pontos por acionamento e 2 pulsos DST por envio.

As imagens do papel e do display ficam em `teste/saida/`.
