# Controle Wii via ESP32 + IMU (Protocolo DSU/cemuhook)

![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.x%20%2F%20v6.x-blue)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS-green)
![Plataforma](https://img.shields.io/badge/plataforma-ESP32-orange)
![Protocolo](https://img.shields.io/badge/protocolo-DSU%20%2F%20cemuhook-blueviolet)
![Licença](https://img.shields.io/badge/licença-MIT-lightgrey)

Firmware para ESP32 que transforma um conjunto de botões + um sensor IMU (MPU‑6500/9250) em um **Wii Remote emulado**, expondo os dados de botões, acelerômetro e giroscópio ao **Dolphin Emulator** via protocolo **DSU (cemuhook)** sobre Wi‑Fi/UDP. Projeto desenvolvido para a disciplina de **Sistemas Embarcados** (Engenharia da Computação — UTFPR), com o objetivo de demonstrar conceitos de RTOS: **tasks, queue e mutex** rodando concorrentemente sobre o FreeRTOS.

---

## Sumário

- [Visão geral](#visão-geral)
- [Funcionalidades](#funcionalidades)
- [Arquitetura (RTOS)](#arquitetura-rtos)
- [Hardware necessário](#hardware-necessário)
- [Pinagem](#pinagem)
- [Software necessário](#software-necessário)
- [Estrutura do projeto](#estrutura-do-projeto)
- [Como compilar e gravar](#como-compilar-e-gravar)
- [Como usar](#como-usar)
- [Protocolo DSU / cemuhook](#protocolo-dsu--cemuhook)
- [Conceitos de RTOS demonstrados](#conceitos-de-rtos-demonstrados)
- [Limitações e possíveis melhorias](#limitações-e-possíveis-melhorias)
- [Contexto acadêmico](#contexto-acadêmico)
- [Licença](#licença)
- [Referências](#referências)

---

## Visão geral

O ESP32 funciona como um **Access Point Wi‑Fi** e um **servidor UDP** que implementa o protocolo DSU (também chamado *cemuhook*), nativamente suportado pelo Dolphin Emulator para emular um Wii Remote com motion real. O firmware lê 11 botões físicos e um IMU de 6 eixos (acelerômetro + giroscópio), monta os pacotes no formato esperado pelo protocolo e os transmite continuamente a 60 Hz para o PC, onde o Dolphin já cuida de toda a calibração, fusão de eixos e binding — sem necessidade de recompilar o firmware caso algum eixo precise ser invertido.

Não há pilha BLE HID, descriptor de gamepad nem conversão de ângulo para joystick: o caminho é **sensor → estrutura de estado compartilhada → pacote DSU → UDP**.

## Funcionalidades

- 11 botões físicos mapeados (D‑pad, A, B, 1, 2, Home, +, -), lidos por interrupção (ISR) com debounce natural via fila.
- Leitura do IMU MPU‑6500/6050/9250 via I2C (400 kHz), com:
  - Calibração automática do bias do giroscópio na inicialização.
  - Zona morta (deadzone) para eliminar ruído estático do giroscópio.
  - Suavização exponencial (EMA) para reduzir jitter sem afetar a resposta.
- Servidor Wi‑Fi em modo **Access Point** (não depende de roteador).
- Implementação do **handshake e streaming do protocolo DSU/cemuhook**, compatível com o cliente nativo do Dolphin Emulator.
- Arquitetura 100% baseada em **tasks FreeRTOS independentes**, sincronizadas por fila e mutexes — sem nenhuma variável global acessada sem proteção.

## Arquitetura (RTOS)

O firmware roda **4 tasks concorrentes**, criadas em `app_main()`:

| Task                 | Responsabilidade                                                                 | Prioridade |
|-----------------------|-----------------------------------------------------------------------------------|:----------:|
| `btConsumer`          | Consome a fila `queueBT` (alimentada pela ISR dos botões) e atualiza `g_state.buttons` | 10 |
| `imu_task`            | Lê o MPU via I2C, calibra/suaviza e publica `accel`/`gyro` em `g_state`            | 5 |
| `udp_listener_task`   | Atende ao handshake do protocolo DSU e registra o endereço do cliente (Dolphin)   | 6 |
| `udp_sender_task`     | Envia o snapshot atual de `g_state` ao cliente DSU registrado, a 60 Hz            | 6 |

Sincronização entre tasks:

- **1 fila** (`queueBT`) — produzida pela ISR dos botões, consumida por `btConsumer`.
- **2 mutexes** — `stateMutex` (protege o estado do controle `g_state`) e `clientMutex` (protege o endereço/flag do cliente DSU inscrito).

```
┌──────────────┐   ISR    ┌───────────┐      ┌─────────────┐
│ 11 botões    │ ───────▶ │ queueBT   │ ───▶ │ btConsumer  │──┐
│ (GPIO + INT) │          └───────────┘      └─────────────┘  │
└──────────────┘                                              ▼
┌──────────────┐   I2C    ┌─────────────┐            ┌────────────────┐
│ MPU‑6500/9250 │ ───────▶ │ imu_task     │ ────────▶ │ g_state         │
│ (acel+giro)   │          └─────────────┘            │ (stateMutex)    │
└──────────────┘                                      └───────┬────────┘
                                                               │ lê (60 Hz)
                                                               ▼
┌────────────────────┐  handshake DSU   ┌─────────────────────┐
│ Dolphin (PC)        │ ───────────────▶ │ udp_listener_task    │
│ (cliente DSU/UDP)   │                  └──────────┬───────────┘
│                     │   stream DSU 60Hz            │ registra cliente
│                     │ ◀───────────────────────────┐│
└────────────────────┘                              ▼▼
                                            ┌──────────────────┐
                                            │ udp_sender_task   │
                                            └──────────────────┘
```

## Hardware necessário

- 1x placa de desenvolvimento **ESP32** (qualquer variante com I2C e Wi‑Fi).
- 1x IMU **MPU‑6500**, **MPU‑6050** ou **MPU‑9250** (6 ou 9 eixos — apenas acelerômetro/giroscópio são usados).
- 11x botões/push‑buttons (D‑pad, A, B, 1, 2, Home, +, -).
- Resistores de pull‑up não são necessários (pull‑up interno do ESP32 habilitado em firmware).
- Fonte/bateria e protoboard ou PCB conforme a montagem do projeto.

## Pinagem

### I2C (IMU)

| Sinal | GPIO |
|-------|------|
| SDA   | GPIO21 |
| SCL   | GPIO22 |

> Endereço I2C do sensor: `0x68` (AD0 em GND) · Frequência: 400 kHz.

### Botões

| Botão       | GPIO |
|-------------|------|
| ▲ (Up)      | GPIO13 |
| ▼ (Down)    | GPIO14 |
| ◀ (Left)    | GPIO15 |
| ▶ (Right)   | GPIO16 |
| A           | GPIO17 |
| B           | GPIO18 |
| 1           | GPIO19 |
| 2           | GPIO23 |
| Home        | GPIO25 |
| +           | GPIO26 |
| -           | GPIO27 |

Todos os botões usam pull‑up interno (`GPIO_PULLUP_ENABLE`) e interrupção em qualquer borda (`GPIO_INTR_ANYEDGE`) — ou seja, são **ativos em nível baixo** (conectar o pino ao GND ao pressionar).

---

## Design do Hardware (PCB)

Abaixo estão os detalhes do esquemático e as visualizações em 3D da placa de circuito impresso desenvolvida no KiCad para este projeto.

### Esquemático
![Esquemático do Controle Wii](hardware/docs/pcb.png)

### Visualização 3D
![PCB 3D - Vista Frontal](hardware/docs/pcb3dfrente.png)

![PCB 3D - Vista Traseira](hardware/docs/pcb3dtras.png)

---

## Software necessário

- **ESP‑IDF v5.x ou v6.x** ([guia de instalação oficial](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/index.html))
- **Dolphin Emulator** (qualquer versão recente com suporte a *DSU Client* em Controllers → Wiimote → Alternate Input Sources)
- Um PC com placa de Wi‑Fi para se conectar ao Access Point criado pelo ESP32

## Estrutura do projeto

```
.
├── main/
│   ├── main.c            # Firmware completo (tasks, IMU, Wi-Fi, protocolo DSU)
│   └── CMakeLists.txt    # Dependências do componente (ver seção abaixo)
├── CMakeLists.txt        # CMakeLists raiz do projeto ESP-IDF
└── README.md
```

## Como compilar e gravar

1. **Clone o repositório** e entre na pasta do projeto:
   ```bash
   git clone <url-do-seu-repositorio>
   cd <pasta-do-projeto>
   ```

2. **Configure as credenciais do Access Point** em `main.c` (antes de compilar):
   ```c
   #define ESP_WIFI_SSID      "Controle_Wii_ESP32"
   #define ESP_WIFI_PASS      "12345678"   // mínimo de 8 caracteres
   ```

3. **Garanta as dependências do componente** em `main/CMakeLists.txt`, adicionando aos `REQUIRES`:
   ```
   esp_wifi esp_netif esp_event nvs_flash lwip esp_rom driver
   ```

4. **Configure o target e compile**:
   ```bash
   idf.py set-target esp32
   idf.py build
   ```

5. **Grave e monitore** (substitua `<PORTA>` pela porta serial do seu ESP32):
   ```bash
   idf.py -p <PORTA> flash monitor
   ```

6. No log serial, anote o IP impresso pelo Access Point (por padrão `192.168.4.1`).

## Como usar

1. Ligue o ESP32 e **mantenha o controle parado** durante a inicialização — o firmware calibra o bias do giroscópio em repouso automaticamente (leva menos de 2 segundos; acompanhe pelo log serial).
2. No PC, conecte-se à rede Wi‑Fi criada pelo ESP32 (SSID/senha definidos em `main.c`).
3. Abra o **Dolphin Emulator** e vá em:
   `Controllers → Wiimote → Alternate Input Sources → DSU Client → Enable`
4. Configure:
   - **Server IP**: o IP impresso no log serial do ESP32 (padrão `192.168.4.1`)
   - **Port**: `26760`
5. Na tela de configuração do DSU Client, mapeie cada eixo (Accel Up/Down/Left/Right/Forward/Backward, Gyro Pitch/Yaw/Roll) e marque **Invert** se algum eixo estiver espelhado — não é necessário recompilar o firmware para isso.
6. Pressione os botões e movimente o controle: o Dolphin deve refletir os botões e o motion em tempo real.

## Protocolo DSU / cemuhook

O firmware implementa o subconjunto do protocolo necessário para um único controlador:

| Mensagem               | Direção          | Função |
|-------------------------|------------------|--------|
| `DSU_MSG_VERSION`       | Cliente → Servidor | Consulta a versão suportada do protocolo |
| `DSU_MSG_PORTS_INFO`    | Cliente → Servidor | Consulta quais "slots"/controladores estão conectados |
| `DSU_MSG_PAD_DATA_REQ`  | Cliente → Servidor | Inscreve o cliente para receber o stream contínuo de dados |

Após o handshake (`PAD_DATA_REQ`), o ESP32 passa a transmitir continuamente, a 60 Hz, um pacote com botões, sticks (não utilizados, fixos no centro), timestamp, acelerômetro (em *g*) e giroscópio (em °/s) — sem que o cliente precise solicitar novamente a cada quadro.

Referência da especificação: [github.com/v1993/cemuhook-protocol](https://github.com/v1993/cemuhook-protocol)

## Conceitos de RTOS demonstrados

Este projeto foi estruturado deliberadamente para evidenciar, em código real, os seguintes mecanismos do FreeRTOS:

- **Tasks**: 4 tasks independentes, cada uma com responsabilidade única, criadas com prioridades diferentes conforme a criticidade (leitura de botão > rede > IMU).
- **Queue**: comunicação assíncrona e segura entre a ISR dos botões e a task `btConsumer`, sem necessidade de polling.
- **Mutex**: proteção de duas regiões de estado compartilhado (`g_state` e o endereço do cliente DSU) contra condições de corrida entre tasks que leem/escrevem em momentos diferentes.
- **Temporização periódica determinística**: uso de `xTaskDelayUntil` em `imu_task` e `udp_sender_task` para manter taxas fixas de 60 Hz, evitando drift acumulado de `vTaskDelay`.
- **ISR segura**: a rotina de interrupção dos botões usa exclusivamente APIs `...FromISR` e cede a CPU à task de maior prioridade quando necessário (`portYIELD_FROM_ISR`).

## Limitações e possíveis melhorias

- Suporta apenas **1 cliente DSU simultâneo** (`MAX_STA_CONN = 1`), adequado para um único PC.
- A calibração do giroscópio é feita uma única vez na inicialização; se o controle for movido durante o boot, o bias calculado pode ficar incorreto (basta reiniciar o ESP32 com o controle em repouso).
- Os sticks analógicos e gatilhos não são utilizados (ficam fixos no centro/zero) — o projeto é focado em botões digitais + motion.
- Não há filtro de fusão de orientação (AHRS) no firmware: o Dolphin realiza essa etapa a partir dos dados crus de acelerômetro/giroscópio.
- Possíveis evoluções futuras: suporte a múltiplos clientes, leitura de bateria real, uso de deep sleep entre sessões.

## Contexto acadêmico

Projeto desenvolvido para a disciplina de **Sistemas Embarcados**, no curso de Engenharia da Computação — **UTFPR (Universidade Tecnológica Federal do Paraná)**, com foco na aplicação prática de conceitos de sistemas operacionais de tempo real (RTOS) em um caso de uso completo e funcional.

## Licença

Este projeto é distribuído sob a licença **MIT** — veja o arquivo `LICENSE` para mais detalhes.

## Referências

- [Especificação do protocolo DSU/cemuhook](https://github.com/v1993/cemuhook-protocol)
- [Documentação oficial do ESP-IDF](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/)
- [Documentação do FreeRTOS](https://www.freertos.org/Documentation/RTOS_book.html)
- [Dolphin Emulator — Wiki oficial](https://wiki.dolphin-emu.org/)
