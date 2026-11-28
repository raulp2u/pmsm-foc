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

Na partida, o firmware alinha o rotor e usa a rampa em malha aberta. Em
FOC, os PIs de corrente rodam a 2 kHz. O PI de velocidade roda antes dos
PIs de corrente a cada décimo ciclo e mantém a referência de `iq`
entre atualizações. Os ângulos associados às amostras são previstos para
o instante de aquisição a partir da rampa ou do PLL. O observador
processa o lote respeitando o intervalo real entre amostras e usa a
média dos duties aplicados ao longo desse intervalo no modelo de BEMF.

O PLL integra a fase com sua saída completa, P + I. A realimentação do
PI de velocidade usa o estado I com um passa-baixas de primeira ordem
executado a 2 kHz e corte inicial de 80 Hz. Esse corte é ajustável e deve
ser avaliado junto à banda da malha externa. A referência `wref` fica
em rad/s elétricos. O valor de partida, 450 rad/s elétricos, equivale a
71,6 Hz elétricos e cerca de 179 rpm para 48 polos.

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
