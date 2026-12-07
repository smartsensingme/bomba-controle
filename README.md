# bomba-controle

Firmware em tempo real para **controle de nível em malha fechada (PI)** usando **ESP32-S3-SUPERMINI** e **ESP-IDF v6.0**, com aquisição contínua por DMA a **1 kHz**, acionamento bidirecional de bomba via ponte H **BTS7960 (IBT-2)** e telemetria estatística a cada 20 s pela USB nativa.

---

## Principais Características

- **Malha fechada determinística a 1000 Hz (Core 1):**
  - Aquisição contínua de 2 canais no `ADC1` via DMA (`APB_SARADC` configurado para 2000 conversões/s = 1000 frames/s).
  - Calibração por tabela (*Look-Up Table* em RAM) gerada na inicialização com o esquema de calibração de fábrica do ESP32-S3.
  - Filtro passa-baixas IIR de 1ª ordem configurável (`ADC_FILTER_FC_HZ`).
  - Escalonamento linear configurável para o sensor (`PAR_A`, `PAR_B`) e para a referência (`PAR_C`, `PAR_D`).
  - Controlador PI com *anti-windup* (`embedded_pidr`) rodando em IRAM.
  - Acionamento de ponte H por MCPWM a 20 kHz com *dead-time* de 50 µs (`esp_engine_driver`, *cache-safe* em IRAM).
  - Proteção automática: em caso de falha de leitura do ADC, zera o comando e reseta o integrador; em caso de falha de atuação, coloca a ponte H em `COAST` (roda livre).
- **Telemetria isolada no Core 0:**
  - Relatórios completos a cada 20 s via **USB Serial/JTAG** (estatísticas de DMA, `V_ref`, `V_s`, `Erro`, `u`, saturação, reversões e parcelas `P`/`I`), sem impactar o *jitter* da malha no Core 1.
- **Modo Demo (HIL — *Hardware-in-the-Loop*):**
  - Quando `DEMO_MODE = 1`, o firmware simula uma planta de 1ª ordem e sintetiza sua saída em tensão via PWM LEDC de 12 bits no `GPIO 7` (ligado via filtro RC ao `GPIO 1`), permitindo validar toda a malha de controle na bancada antes de conectar o tanque real.

---

## Mapeamento de Pinos (ESP32-S3-SUPERMINI)

| Sinal | GPIO | Descrição |
| :--- | :---: | :--- |
| `V_s` (Sensor de nível) | **GPIO 1** (`ADC1_CH0`) | Saída condicionada do transdutor de pressão (0–3,1 V linear; máx. 3,3 V) |
| `V_ref` (Referência) | **GPIO 2** (`ADC1_CH1`) | Potenciômetro de *setpoint* (0–3,1 V linear; máx. 3,3 V) |
| `RPWM` (+) | **GPIO 4** | Ponte H — bombeamento no sentido positivo (`u > 0`) |
| `LPWM` (-) | **GPIO 5** | Ponte H — bombeamento no sentido negativo (`u < 0`) |
| `ENABLE` | **GPIO 6** | Ponte H — habilitação (`R_EN` + `L_EN`) |
| `DemoPWM` (HIL) | **GPIO 7** | Saída LEDC 12 bits usada apenas com `DEMO_MODE = 1` |

Consulte também os diagramas em [`docs/`](docs/):
- [`docs/schematic.pdf`](docs/schematic.pdf) — esquemático do projeto
- [`docs/diagrama-ligacoes-demo.svg`](docs/diagrama-ligacoes-demo.svg) — ligações de bancada para o Modo Demo
- [`docs/esp32-s3-cupermini/esp32-s3-supermini-pinout.svg`](docs/esp32-s3-cupermini/esp32-s3-supermini-pinout.svg) — pinagem da ESP32-S3-SUPERMINI

---

## Dependências

Gerenciadas automaticamente pelo IDF Component Manager (`main/idf_component.yml`):
- **ESP-IDF** `>= 6.0`
- [`embedded_pidr`](https://github.com/smartsensingme/embedded_pidr) — controlador PI/PID com *anti-windup* em IRAM
- [`esp_engine_driver`](https://github.com/smartsensingme/esp-engine-driver-) — driver MCPWM para ponte H BTS7960/IBT-2

---

## Como Compilar, Gravar e Monitorar

Com o ambiente do **ESP-IDF v6.0** ativado no terminal:

```bash
idf.py set-target esp32s3
idf.py build
idf.py flash monitor
```

Para encerrar o monitor serial, pressione `Ctrl+]`.

---

## Configuração e Uso na Planta Real

Os parâmetros de sintonia e calibração ficam no topo de [`main/main.c`](main/main.c):
- `DEMO_MODE` (`1` = simulação HIL, `0` = planta real)
- `APP_CONTROL_KP`, `APP_CONTROL_KI`, `APP_CONTROL_AW_TRACKING_S`
- `PAR_A`, `PAR_B`, `PAR_C`, `PAR_D`
- `ADC_FILTER_FC_HZ`

Para o passo a passo completo de **calibração de `PAR_A..D`**, **sintonia prática de `Kp` e `Ki`** e **explicação detalhada do relatório de 20 s**, consulte o [`TUTORIAL.md`](TUTORIAL.md).

---

## Estrutura do Projeto

```text
bomba-controle/
├── CMakeLists.txt          # Configuração raiz do projeto (MINIMAL_BUILD)
├── sdkconfig.defaults      # Defaults do ESP32-S3 (240 MHz, IRAM, USB-JTAG, Ponte H)
├── README.md               # Visão geral do projeto
├── TUTORIAL.md             # Guia prático de calibração, sintonia e leitura dos logs
├── docs/                   # Esquemático, pinout e diagrama do modo demo
└── main/
    ├── CMakeLists.txt
    ├── idf_component.yml   # Dependências (embedded_pidr, esp_engine_driver)
    └── main.c              # Malha de controle (Core 1) e telemetria (Core 0)
```
