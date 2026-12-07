# Tutorial Prático: Colocando o `bomba-controle` na Planta Real

Este guia mostra o caminho direto para levar o firmware do modo demonstração (`DEMO_MODE`) para um **tanque de nível real**, com:
- um **transdutor de pressão** que entrega uma tensão proporcional ao nível;
- um **potenciômetro** para definir a referência (`V_ref`);
- uma **bomba bidirecional** acionada pela ponte H, cujo comando `u` varia de `-100%` a `+100%` (módulo = velocidade, sinal = sentido de bombeamento).

---

## 1. Conexões e Cuidados Elétricos

| Sinal | GPIO | Função |
| :--- | :---: | :--- |
| Sensor de nível (`V_adc_s`) | **GPIO 1** (`ADC1_CH0`) | Saída em tensão do transdutor de pressão |
| Referência (`V_adc_ref`) | **GPIO 2** (`ADC1_CH1`) | Cursor do potenciômetro de *setpoint* |
| Ponte H — `RPWM` (+) | **GPIO 4** | Bombeamento no sentido positivo (`u > 0`, enche) |
| Ponte H — `LPWM` (-) | **GPIO 5** | Bombeamento no sentido negativo (`u < 0`, esvazia) |
| Ponte H — `ENABLE` | **GPIO 6** | Habilitação da ponte H (`R_EN` + `L_EN`) |
| Saída Demo HIL | **GPIO 7** | **Desconectar** o filtro RC ao usar a planta real |

> **Atenção:** O ADC do ESP32-S3 (`ADC_ATTEN_DB_12`) lê de forma linear entre **0,0 V e ~3,1 V** e **nunca pode receber mais de 3,3 V**. Se o seu transdutor trabalhar em 0–5 V, 0–10 V ou 4–20 mA, condicione o sinal (divisor resistivo / circuito de condicionamento) antes de ligar no `GPIO 1`.

---

## 2. O Que Alterar em `main/main.c`

Tudo que você precisa ajustar está no bloco inicial de `main/main.c`:

1. **Desativar o Modo Demo (linha 74):**
   ```c
   #define DEMO_MODE                       0
   ```
2. **Manter a faixa bidirecional do atuador (linhas 43–44):**
   ```c
   #define APP_CONTROL_OUTPUT_MIN         -100.0f
   #define APP_CONTROL_OUTPUT_MAX          100.0f
   ```
3. **Configurar as escalas `PAR_A`, `PAR_B`, `PAR_C`, `PAR_D` (linhas 47–52)** conforme a Seção 3.
4. **Configurar `APP_CONTROL_KP`, `APP_CONTROL_KI` e `APP_CONTROL_AW_TRACKING_S` (linhas 40–42)** conforme a Seção 4.
5. *(Opcional)* **Filtro do ADC (linha 55):** `ADC_FILTER_FC_HZ` está em `20.0f` Hz. Se a água tiver muita agitação/ruído no sensor, você pode reduzir para `2.0f`–`5.0f` Hz.

---

## 3. Como Ajustar `PAR_A`, `PAR_B`, `PAR_C` e `PAR_D`

No código (`main/main.c`, linhas 506–507), as tensões lidas no ADC passam por uma conversão linear antes de entrar no controlador:

```c
v_s   = PAR_A * level_filtered + PAR_B;   // Nivel medido
v_ref = PAR_C * ref_filtered   + PAR_D;   // Nivel desejado (referencia)
```

O erro do controlador é simplesmente `erro = v_ref - v_s`. Por isso, a única exigência é que **`v_s` e `v_ref` estejam na mesma unidade física** (por exemplo, ambos em **cm de coluna d'água**).

> **Nota sobre os logs:** O relatório serial de 20 s imprime a letra `V` por padrão (`V_s`, `V_ref`, `Erro`), mas o algoritmo trabalha na unidade que você escolher em `PAR_A..D`. Se calibrar em **cm**, interprete esses números como **cm**.

### 3.1 Definindo `PAR_A` e `PAR_B` direto pelo transdutor

Com o transdutor em mãos (pelo datasheet ou medindo duas alturas conhecidas com um multímetro), você conhece dois pontos da curva linear do sensor:
- Nível $h_1$ $\rightarrow$ tensão $V_1$ na entrada do `GPIO 1`
- Nível $h_2$ $\rightarrow$ tensão $V_2$ na entrada do `GPIO 1`

*(Se o datasheet der a curva em pressão $P$, lembre que para água $1\text{ kPa} \approx 10{,}2\text{ cm}$ de coluna d'água, pois $P = \rho g h$.)*

A reta que converte tensão em nível é:

$$\text{PAR\_A} = \frac{h_2 - h_1}{V_2 - V_1}, \qquad \text{PAR\_B} = h_1 - \text{PAR\_A} \cdot V_1$$

### 3.2 Definindo `PAR_C` e `PAR_D` pelo potenciômetro

O potenciômetro varia de $V_{\text{ref},1}$ (mínimo, geralmente $\approx 0\text{ V}$) até $V_{\text{ref},2}$ (máximo, ex.: $3{,}1\text{ V}$ ou $3{,}3\text{ V}$). Basta escolher qual faixa de nível $[h_{\min}, h_{\max}]$ você quer comandar ao girar o potenciômetro de ponta a ponta:

$$\text{PAR\_C} = \frac{h_{\max} - h_{\min}}{V_{\text{ref},2} - V_{\text{ref},1}}, \qquad \text{PAR\_D} = h_{\min} - \text{PAR\_C} \cdot V_{\text{ref},1}$$

### 3.3 Exemplo Numérico

Suponha um tanque onde queremos controlar o nível em **centímetros**, entre **5 cm e 35 cm** (deixando margem de segurança no fundo e na borda de um tanque de 40 cm):

1. **Transdutor de pressão:**
   - Pelo datasheet (já considerando o circuito condicionador para o ESP32-S3):
     - Em $h_1 = 0\text{ cm}$ (pressão atmosférica / tanque vazio): $V_1 = 0{,}50\text{ V}$
     - Em $h_2 = 40\text{ cm}$: $V_2 = 2{,}50\text{ V}$
   - Cálculo:
     $$\text{PAR\_A} = \frac{40 - 0}{2{,}50 - 0{,}50} = \frac{40}{2{,}00} = 20{,}0\text{ cm/V}$$
     $$\text{PAR\_B} = 0 - 20{,}0 \times 0{,}50 = -10{,}0\text{ cm}$$
   - Conferência rápida:
     - Se $V_{\text{adc},s} = 0{,}50\text{ V} \Rightarrow v_s = 20{,}0 \times 0{,}50 - 10{,}0 = 0{,}0\text{ cm}$.
     - Se $V_{\text{adc},s} = 1{,}50\text{ V} \Rightarrow v_s = 20{,}0 \times 1{,}50 - 10{,}0 = 20{,}0\text{ cm}$.
     - Se $V_{\text{adc},s} = 2{,}50\text{ V} \Rightarrow v_s = 20{,}0 \times 2{,}50 - 10{,}0 = 40{,}0\text{ cm}$.

2. **Potenciômetro de referência:**
   - Alimentado em 3,3 V, mas considerando a faixa linear útil do ADC até $3{,}10\text{ V}$:
     - Mínimo: $V_{\text{ref},1} = 0{,}00\text{ V} \rightarrow h_{\min} = 5\text{ cm}$
     - Máximo: $V_{\text{ref},2} = 3{,}10\text{ V} \rightarrow h_{\max} = 35\text{ cm}$
   - Cálculo:
     $$\text{PAR\_C} = \frac{35 - 5}{3{,}10 - 0{,}00} \approx 9{,}68\text{ cm/V}$$
     $$\text{PAR\_D} = 5 - 9{,}68 \times 0{,}00 = 5{,}0\text{ cm}$$

No código (`main/main.c`):
```c
#define PAR_A                           20.0f
#define PAR_B                          -10.0f
#define PAR_C                           9.68f
#define PAR_D                           5.0f
```

*(Dica: se após montar no tanque você notar um pequeno deslocamento fixo — por exemplo, a régua marca 15 cm e `V_s` marca 14,2 cm por causa da altura de instalação do transdutor — basta somar `+0.8f` em `PAR_B`.)*

---

## 4. Ajustando `Kp` e Depois `Ki` Direto em Malha Fechada

Com `PAR_A..D` definidos, o firmware já inicia diretamente em **malha fechada** assim que é energizado (sem precisar enviar comandos pela serial).

### Passo 1 — Escolher um `Kp` inicial seguro (com `Ki = 0`)

Antes de ligar, zere o ganho integral e escolha um `Kp` conservador baseado na sua unidade:

```c
#define APP_CONTROL_KI                  0.0f
```

**Regra prática para o primeiro `Kp`:** pense em qual erro você quer que leve a bomba a cerca de **30% a 50%** de velocidade.
- No exemplo em **cm** (faixa de 30 cm): se quiser que um erro de 10 cm aplique ~30% de PWM, comece com **`APP_CONTROL_KP = 3.0f`** (%/cm).
- Se estiver trabalhando em **Volts** (faixa de 0 a 3 V): se quiser que um erro de 1 V aplique ~30% de PWM, comece com **`APP_CONTROL_KP = 30.0f`** (%/V).

> **Atenção:** Os valores padrão do modo Demo (`Kp = 50`, `Ki = 12`) foram feitos para escala em Volts. Se você mudou `PAR_A..D` para centímetros, **reduza `Kp` proporcionalmente** antes do primeiro teste.

### Passo 2 — Verificar o sentido de bombeamento

1. Posicione o potenciômetro (`V_ref`) próximo ao nível atual do tanque antes de energizar a bomba.
2. Ligue o sistema e aumente um pouco `V_ref` (ex.: +5 cm).
3. Observe:
   - Como `V_ref > V_s`, o comando `u` será **positivo** e o nível **precisa subir**.
   - Se o nível **descer**, desligue a alimentação da bomba e inverta os dois fios do motor na saída da ponte H (ou troque `RPWM`/`LPWM`).

### Passo 3 — Sintonizar `Kp` alternando `V_ref` (ainda com `Ki = 0`)

Com `Ki = 0`, o relatório indicará `modo=FECHADA(P)`. Alterne `V_ref` entre dois pontos (por exemplo, 15 cm e 25 cm) e observe o nível e o relatório de 20 s:

- **O que esperar com `Ki = 0`:** o sistema vai se aproximar de `V_ref`, mas **vai estacionar com um erro de regime permanente** (`Erro med != 0`), especialmente se houver vazão de saída ou atrito/zona morta na bomba. Isso é normal no modo puramente proporcional.
- **Como ajustar `Kp`:**
  1. Se o nível demorar muito para reagir e o erro de regime permanente for grande (com `u` baixo e sem oscilar), **aumente `Kp`** em passos de 50% a 100% (ex.: `3.0` → `5.0` → `8.0`).
  2. Continue subindo `Kp` até que a resposta fique rápida e o erro de regime permanente diminua bem, **mas antes** de o nível começar a oscilar em torno da referência ou a bomba ficar invertendo o sentido o tempo todo (`rev` alto no relatório).
  3. Se passar do ponto (nível oscilando ou bomba "tremendo"), recue `Kp` para cerca de **60% a 70%** do valor onde começou a oscilar.

### Passo 4 — Introduzir e ajustar `Ki` observando o erro de regime permanente

Agora o papel do termo integral (`Ki`) é **zerar o erro de regime permanente** que sobrou do Passo 3.

1. **Valor inicial de `Ki`:** comece pequeno, por volta de **`Ki = 0.05 * Kp` a `0.10 * Kp`**.
   - No exemplo com `Kp = 5.0`, comece com `APP_CONTROL_KI = 0.25f` ou `0.50f`.
2. **Teste alternando `V_ref`:**
   - Observe a linha `Erro` no relatório de 20 s após o nível estabilizar: `Erro med` deve caminhar para **`0.000`**.
   - Observe a linha `PI`: em regime permanente, `P_med` tende a `0%` e `I_med` assume exatamente o esforço necessário para manter o tanque no nível (compensando vazão de saída ou zona morta).
3. **Como refinar `Ki`:**
   - **Erro demora demais para zerar** (cai bem devagar após chegar perto de `V_ref`): **aumente `Ki`** gradualmente (ex.: +50% por vez).
   - **Nível passa bastante do alvo (*overshoot*) e fica oscilando devagar** para cima e para baixo de `V_ref`: `Ki` está alto demais — **reduza `Ki`** pela metade.
   - **Bomba fica invertendo o sentido em regime permanente** (`rev` subindo sem você mexer em `V_ref`): reduza um pouco `Ki` (ou `Kp`) e verifique se há ruído excessivo em `V_s` (`dp` alto).

### Passo 5 — Conferir o Anti-Windup (`APP_CONTROL_AW_TRACKING_S`)

Dê um degrau grande em `V_ref` (ex.: de 10 cm direto para 30 cm) para forçar a bomba a chegar em `±100%` (`sat > 0%` no relatório):
- Se ao chegar em 30 cm o nível **passar demais do alvo** e demorar para voltar, o integrador acumulou excesso durante a saturação.
- Ajuste `APP_CONTROL_AW_TRACKING_S` (padrão `1.0f` s): valores menores (ex.: `0.5f` s) descarregam o integrador mais rápido; um bom ponto de referência teórico é $T_t \approx K_p / K_i$ (ou metade disso).

---

## 5. Entendendo o Relatório Serial de 20 s

A cada **20 segundos**, o Core 0 imprime um resumo estatístico de tudo que aconteceu na malha de controle durante aquela janela (aproximadamente 20.000 amostras a 1 kHz). Exemplo típico de saída:

```text
I (40012) bomba_ctrl: === Relatorio 20s | uptime=40.000 s | modo=FECHADA(PI) | Kp=5.0000 Ki=0.5000 ===
I (40013) bomba_ctrl: DMA (janela 20.000 s): frames=20000 (1000.000 Hz) | max_pending=1 backlog=0 pool_overflow=0 read_errors=0
I (40015) bomba_ctrl: V_ref (janela): med=20.010 V [19.980, 20.040] | V_adc_ref_med=1.551 V | inst=20.005 V
I (40018) bomba_ctrl: V_s   (janela): med=19.998 V [19.920, 20.070] dp=0.025 V pp=0.150 V | V_adc_s_med=1.500 V | inst=20.001 V
I (40021) bomba_ctrl: Erro  (janela): med=+0.012 V rms=0.028 V max_abs=0.085 V | inst=+0.004 V
I (40024) bomba_ctrl: u     (janela): med=+18.420% [+15.100, +22.300]% sat=0.00% rev=0 | inst=+18.350%
I (40027) bomba_ctrl: PI    (janela 20000 frames): P_med=+0.060% I_med=+18.360% | inst: P=+0.020% I=+18.330%
```

### O que significa cada linha

1. **Cabeçalho (`=== Relatorio 20s ... ===`)**
   - `uptime`: tempo total desde o boot da placa (em segundos).
   - `modo`: estado da malha — `FECHADA(PI)` quando `Ki > 0`, `FECHADA(P)` quando `Ki == 0`, ou `FALHA(COAST)` se ocorreu alguma falha de atuação e a bomba foi colocada em roda livre por segurança.
   - `Kp` / `Ki`: ganhos atualmente compilados no firmware.

2. **Saúde da aquisição em tempo real (`DMA`)**
   - `frames` e `(Hz)`: total de frames válidos lidos do ADC na janela e taxa efetiva (deve ficar em torno de **20.000 frames / 1000 Hz**).
   - `max_pending`: máximo de notificações de DMA acumuladas antes da tarefa de controle processar (ideal: **`1`**).
   - `backlog`: quantas vezes a tarefa de controle atrasou e encontrou mais de 1 frame esperando (ideal: **`0`**).
   - `pool_overflow`: estouros do buffer DMA do ADC (ideal: **`0`**).
   - `read_errors`: falhas de leitura ou timeout de frame do ADC (ideal: **`0`**).

3. **Referência (`V_ref`)**
   - `med [min, max]`: valor médio, mínimo e máximo da referência já convertida por `PAR_C`/`PAR_D` na janela de 20 s.
   - `V_adc_ref_med`: tensão média **bruta (após calibração e filtro IIR)** lida no `GPIO 2` — útil para conferir o potenciômetro.
   - `inst`: último valor instantâneo de `V_ref` no fim da janela.

4. **Variável medida / nível (`V_s`)**
   - `med [min, max]`: nível médio, mínimo e máximo convertido por `PAR_A`/`PAR_B`.
   - `dp` e `pp`: **desvio-padrão** e **pico a pico** (`max - min`) de `V_s` na janela — excelente indicador de ruído do transdutor ou oscilação do nível.
   - `V_adc_s_med`: tensão média lida no `GPIO 1` antes de `PAR_A`/`PAR_B` — útil para conferir a calibração do transdutor.
   - `inst`: último valor instantâneo de `V_s` no fim da janela.

5. **Erro de controle (`Erro = V_ref - V_s`)**
   - `med`: **erro médio na janela** — é o principal número para avaliar o **erro de regime permanente** ao sintonizar `Ki` (deve tender a `0.000`).
   - `rms`: erro quadrático médio (*Root Mean Square*) — mede a magnitude típica do erro mesmo quando ele oscila entre positivo e negativo.
   - `max_abs`: maior erro absoluto ocorrido nos últimos 20 s (útil para medir *overshoot* ou pico após mudar `V_ref`).
   - `inst`: erro instantâneo no último frame da janela.

6. **Sinal de controle aplicado à bomba (`u`)**
   - `med [min, max]`: duty cycle médio, mínimo e máximo enviado à ponte H (`-100%` a `+100%`).
   - `sat`: porcentagem dos frames em que o controlador ficou **saturado** no limite (`±100%`).
   - `rev`: número de **reversões de sentido** da bomba (trocas de sinal entre `+` e `-`) durante os 20 s.
   - `inst`: comando instantâneo no fim da janela.

7. **Parcelas internas do controlador (`PI`)**
   - `P_med` / `I_med`: média das contribuições proporcional e integral na janela. Em regime permanente com `Ki > 0`, `P_med` tende a `0%` e `I_med` sustenta o esforço da bomba.
   - `inst: P=... I=...`: valores instantâneos das parcelas proporcional e integral no último frame.

---

## 6. Resumo Rápido de Diagnóstico pela Telemetria

| O que você vê na prática / no log | Diagnóstico | Ajuste |
| :--- | :--- | :--- |
| `Erro med != 0` fixo (com `Ki = 0`) | Normal do modo só P | Subir `Kp` até boa rapidez, depois ligar `Ki` |
| `Erro med` cai muito devagar até zero | Ação integral fraca | Aumentar `Ki` |
| Nível passa muito do alvo e oscila devagar | Ação integral forte demais | Reduzir `Ki` |
| Oscilação rápida / bomba mudando de sentido (`rev` alto) | `Kp` alto ou ruído no sensor | Reduzir `Kp` e/ou baixar `ADC_FILTER_FC_HZ` |
| *Overshoot* só depois de `sat > 0%` | *Windup* na saturação | Ajustar `APP_CONTROL_AW_TRACKING_S` |
| `V_s` com `dp` alto mesmo com água parada | Ruído elétrico no transdutor | Revisar aterramento e reduzir `ADC_FILTER_FC_HZ` (ex.: `5.0f`) |
