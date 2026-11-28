# pmsm-foc
it spins but something feels off

hardware schematics:
[schem1.pdf](https://github.com/user-attachments/files/23783332/schem1.pdf)

[schem2.pdf](https://github.com/user-attachments/files/23783331/schem2.pdf)


## Firmware da branch ENADE

O firmware usa HSI/PLL a 150 MHz e TIM1 centralizado com ARR=3750.
O evento de atualização do timer ocorre no topo da portadora, uma vez a
cada 50 µs. CCR1–CCR3 acionam as saídas complementares. CCR4 é interno e
gera o trigger comum dos dois ADCs na descida do contador. No pior duty
nominal (90%), a janela lógica de todos os low-sides ligados mede 5 µs.
O trigger fica aproximadamente 1,25 µs depois do centro dessa janela,
antes da próxima comutação. A janela analógica deve ser medida na placa.

| Tempo no lote | Operação |
|---|---|
| 0–250 µs | Cinco pares de corrente nos períodos 0–4. ADC1 mede W pelo OPAMP1. ADC2 mede V pelo OPAMP2 e depois Vbus. |
| Fim do quinto par | O laço principal consome as cinco amostras com seus ângulos, calcula Clarke/Park por amostra, faz a média em dq e gera dez novos trios de CCR. |
| 400 µs | A ISR escreve o último trio do lote atual nos preloads. |
| 450 µs | O último trio entra em vigor. A ISR lê a flag do próximo lote, troca o banco e escreve o primeiro trio novo. |
| 500 µs | O primeiro trio novo entra em vigor. Começa outro lote de aquisição. |

Os ADCs usam DMA circular nos buffers de uma aquisição. Os callbacks
são pareados pelo período do PWM antes de copiar os dados para o banco
de cinco amostras. Os triggers dos períodos 5–9 são suprimidos pelo CCR4.
Durante a calibração de offset, ambos os ADCs recebem triggers em todos
os períodos e as saídas de potência ficam desabilitadas. A troca dos
bancos usa flags atômicas com acquire/release. Uma quebra do prazo ou do
pareamento trava a falha e limpa MOE. O diagnóstico fica em
`drive_fault`. O firmware conserva o dead time de 20 ticks (cerca de
133 ns no novo clock) e o mapa de pinos do inversor.

Os PIs de corrente rodam a 2 kHz desde o alinhamento. A referência
sobe até 2 A em um referencial fixo e depois gira com a rampa I/f de
5 rad/s² elétricos. A troca para FOC exige magnitude de BEMF filtrada
de pelo menos 1 V, captura do PLL e concordância com a rampa durante
100 ms. Na troca, os integradores dos PIs de corrente são inicializados
a partir do último vetor aplicado e das correntes recalculadas no
referencial do PLL. Depois da troca, `id_ref` vai a zero a 2 A/s e
`iq_ref` segue o PI de velocidade a até 20 A/s, com limite de
referência de 3 A.

O observador recompõe a tensão a partir dos duties aplicados e usa o
intervalo real entre as amostras. O PLL normaliza o erro de fase pela
magnitude da BEMF e integra o ângulo com P + I. A velocidade filtrada
do estado I, com corte de 80 Hz, alimenta a previsão do ângulo e o PI
de velocidade a 200 Hz. Dentro do lote de PWM, o firmware gera os dez
vetores por rotação incremental a partir do primeiro vetor e do passo
angular. O setpoint de depuração `wref` está em rad/s elétricos.
O valor inicial de 789,208 rad/s elétricos equivale a cerca de 314 rpm
para 48 polos. A referência em FOC avança a 20 rad/s² elétricos.

A interface do volante depende da definição de mensagens, IDs e
comportamento em perda de comunicação. A placa tem conexões CAN no
esquema e o projeto original configura LPUART, mas o repositório não
define um protocolo do volante.

### Build e verificação

Com GNU Arm Embedded instalado, execute `make` na raiz. O ELF fica em
`build/pmsm-foc.elf`. Use `BUILD=/caminho` para escolher outra pasta.

Na bancada, valide primeiro com a potência desabilitada e alcance do
osciloscópio compatível com o acionamento. Confirme a cadência dos
preloads, os cinco triggers de ADC por lote e o comportamento em falha
de prazo. Depois confira em baixa energia a janela de aquisição, o dead
time efetivo nas portas dos MOSFETs, a escala e polaridade dos shunts e
a captura do PLL na transição para FOC. Os ganhos e a transição para
sensorless precisam de validação na máquina.

Os contadores `control_max_cycles` e `control_speed_max_cycles` registram
o maior tempo de processamento visto pelo DWT, incluindo preempções.
A leitura da flag ocorre no evento de 450 µs. Entre 250 µs e esse evento
há 30.000 ciclos nominais de CPU. Verifique também a folga do último
preload antes da transferência de 500 µs.

### Simulação de partida em host

O modelo usa as rotinas de controle e os callbacks extraídos de
`Core/Src/main.c`, um inversor ideal chaveado e um barramento fixo de
50 V. O ruído uniforme e independente é somado às entradas analógicas
V e W antes da quantização. A opção `--noise-mv` recebe a amplitude
de pico, com sinal positivo ou negativo. `--load` aplica torque
resistente constante desde o início da rampa I/f.

```sh
python3 tools/simulate_startup.py --noise-mv 50 --seed 42 --angle 60 --trace /tmp/50mv.csv
python3 tools/simulate_startup.py --noise-mv 200 --seed 901 --angle 30 --load 0.25 --trace /tmp/200mv.csv
```

Resultados em 90 s. A velocidade em regime é a média dos últimos 5 s.

| Ruído de pico | Semente | Ângulo inicial elétrico | Carga (N·m) | Entrada em FOC (s) | Regime (rpm) | Pico de fase (A) |
|---:|---:|---:|---:|---:|---:|---:|
| 0 mV | 42 | 60° | 0 | 9,41 | 314,02 | 3,62 |
| 50 mV | 42 | 60° | 0 | 11,59 | 313,81 | 4,58 |
| 50 mV | 341 | 120° | 0 | 9,42 | 313,79 | 4,33 |
| 50 mV | 901 | 30° | 0,25 | 10,79 | 312,99 | 4,63 |
| 200 mV | 42 | 60° | 0 | 22,41 | 310,68 | 8,45 |
| 200 mV | 341 | 120° | 0 | 21,38 | 310,81 | 7,72 |
| 200 mV | 901 | 30° | 0,25 | 19,45 | 309,08 | 7,65 |

O modelo executa a sequência dos eventos e a lógica de controle em
host. Dead time, atraso analógico, queda do barramento e tempo de
execução das ISRs requerem medição no alvo. O limite de referência de
3 A não é um limite físico da corrente instantânea de fase.
