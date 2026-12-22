# 8086-rpm-project

![Architecture](https://img.shields.io/badge/architecture-Intel%208086%20(16--bit)-blue)
![Language](https://img.shields.io/badge/language-x86%20Assembly-orange)
![Environment](https://img.shields.io/badge/target-Merlin%20%7C%20DOS%20%2F%20emu8086-lightgrey)
![License](https://img.shields.io/badge/license-MIT-green)

A bare-metal 16-bit Intel 8086 assembly engine that models automotive ECU engine-speed (RPM) telemetry processing, peak-hold tracking, dual-stage shift-light/redline event counting, and frequency-coded alarm flagging—built strictly with core 8086 arithmetic, branching, and pointer instructions (no `MUL`/`DIV` or external libraries).

---

## Overview

Instead of processing arbitrary 16-bit sensor values, this engine encodes engine speed using **RPM / 100 fixed-point scaling**. A single `BYTE` represents `0 – 25,500 RPM` at `100 RPM` resolution (for example, `5AH = 90` represents **9,000 RPM**).

Given an 8-sample capture buffer in memory (`DS:1000H – DS:1007H`), the core routine (`src/telemetry.asm`) performs a single pass to compute:

- **Overflow-safe 16-bit accumulation** using `ADD` with `JNC`/`JC` carry propagation into `DH`.
- **Peak-hold RPM detection** via unsigned subtraction (`SUB` + `JC`) to track the highest captured reading.
- **Dual-threshold violation counting** for shift-light (`>= 8,000 RPM`, `50H`) and critical redline (`>= 9,000 RPM`, `5AH`) samples.
- **Priority-encoded alarm flag** output (`00H`, `01H`, `02H`) driving the companion delay-based pulse generator (`src/delay_alarm.asm`).
- **Software division by 8** via a borrow-safe 16-bit repeated subtraction loop (`SUB AL, 08H` with `AH` borrow propagation) to store both the integer average and exact remainder.

---

## Repository Structure

```text
8086-rpm-telemetry/
├── src/
│   ├── telemetry.asm      # Core 8-sample RPM analysis engine (Merlin syntax, ORG 0200H)
│   └── delay_alarm.asm    # 1 kHz / 2 kHz software delay alarm subroutine (ORG 0300H)
├── docs/
│   └── memory-map.md      # Byte-level layout, timing notes & 9 verified test vectors
├── .gitignore
├── LICENSE
└── README.md
```

---

## Memory Map

All input samples and output registers reside inside the active data segment (`DS`). Multi-byte values follow standard **Intel x86 little-endian** ordering (LSB at the lower address, MSB at the higher address).

### Input Buffer (`DS:1000H – DS:1007H`)

| Address | Size | Field | Encoding |
| :--- | :--- | :--- | :--- |
| `DS:1000H – 1007H` | `BYTE[8]` | Raw RPM Sensor Buffer | Unsigned `RPM / 100` (`00H – FFH` → `0 – 25,500 RPM`) |

### Output & Status Registers (`DS:1100H – DS:110BH`)

| Address | Size | Field | Description |
| :--- | :--- | :--- | :--- |
| `DS:1100H` | `BYTE` | Sum (Low Byte) | LSB of 16-bit accumulated total (`DX` → `DL`) |
| `DS:1101H` | `BYTE` | Sum (High Byte) | MSB of 16-bit accumulated total (`DX` → `DH`) |
| `DS:1102H` | `BYTE` | Average RPM | Integer quotient `Sum / 8` (`RPM / 100`) |
| `DS:1103H` | `BYTE` | Remainder | Exact modulo `Sum mod 8` (`00H – 07H`) |
| `DS:1104H` | `BYTE` | Peak-Hold RPM | Maximum sample seen in the 8-sample window |
| `DS:1105H` | `BYTE` | Shift-Light Count | Number of samples `>= 50H` (**8,000 RPM**) |
| `DS:1106H` | `BYTE` | Redline Count | Number of samples `>= 5AH` (**9,000 RPM**) |
| `DS:1107H` | `BYTE` | Alarm Code | `00H` Normal · `01H` Shift-light (`1 kHz`) · `02H` Redline (`2 kHz`) |
| `DS:1108H` | `BYTE` | Alarm Pin (Sim) | Toggled `01H`/`00H` by `delay_alarm.asm` (settles at `00H`) |
| `DS:1109H – 110AH` | `WORD` | Delay Reload (`DX`) | Little-endian active half-period count (`0000H` / `01F4H` / `00FAH`) |
| `DS:110BH` | `BYTE` | Pulse Count | Completed alarm square-wave cycles (`00H` silent / `04H` active) |

### Threshold Constants & Alarm Priority

| Symbol / Condition | Hex Value | Real-World Meaning | Resulting Flag |
| :--- | :--- | :--- | :--- |
| Normal (`shift == 0` and `redline == 0`) | `< 50H` | Below 8,000 RPM | `DS:1107H = 00H` (off) |
| Shift-light (`sample >= 80`, `redline == 0`) | `>= 50H` | 8,000 – 8,900 RPM | `DS:1107H = 01H` (`1 kHz`) |
| Redline (`redline >= 1`, highest priority) | `>= 5AH` | 9,000 RPM and above | `DS:1107H = 02H` (`2 kHz`) |

---

## Register Usage

| Register | Phase 1: Scan Loop (`SCAN_LOOP`) | Phase 2: Alarm & Division (`DIV_LOOP`) |
| :--- | :--- | :--- |
| `SI` | Pointer to current input byte (`1000H – 1007H`) | — |
| `CX` | Loop counter (`0008H` down to `0000H`) | — |
| `AL` | Current RPM sample | Redline/shift check, then low byte of dividend & final remainder |
| `AH` | Scratch register for threshold `SUB` tests | Alarm code output (`00H–02H`), then high byte of dividend |
| `DX` | 16-bit running sum (`DL` low, `DH` carry-high) | Source copied into `AX` before repeated subtraction |
| `BH` | Running maximum (peak-hold RPM) | — |
| `BL` | Shift-light event counter (`>= 50H`) | Reused as quotient counter after `DS:1105H` and alarm check complete |
| `DI` | Redline event counter (`>= 5AH`) | Copied to `AX` to write `DS:1106H` and evaluate `DS:1107H` |

---

## Program Flow

```mermaid
flowchart TD
    Start(["Start: ORG 0200H"]) --> Init["Init SI=1000H, CX=0008H, DX=0, BH=0, BL=0, DI=0"]
    Init --> Read["Read AL = BYTE PTR [SI]"]
    Read --> AddLow["DL = DL + AL"]
    AddLow --> CarryCheck{"CF == 1?"}
    CarryCheck -- Yes --> IncHigh["DH = DH + 1"]
    CarryCheck -- No --> PeakCmp["AH = AL - BH"]
    IncHigh --> PeakCmp

    PeakCmp --> IsPeak{"CF == 0? (AL >= BH)"}
    IsPeak -- Yes --> UpdatePeak["BH = AL"]
    IsPeak -- No --> ShiftCmp["AH = AL - 50H"]
    UpdatePeak --> ShiftCmp

    ShiftCmp --> IsShift{"CF == 0? (AL >= 8,000 RPM)"}
    IsShift -- Yes --> IncShift["BL = BL + 1"]
    IsShift -- No --> RedCmp["AH = AL - 5AH"]
    IncShift --> RedCmp

    RedCmp --> IsRed{"CF == 0? (AL >= 9,000 RPM)"}
    IsRed -- Yes --> IncRed["DI = DI + 1"]
    IsRed -- No --> NextPtr["SI = SI + 1; LOOP CX"]
    IncRed --> NextPtr

    NextPtr -- "CX > 0" --> Read
    NextPtr -- "CX == 0" --> StoreScan["Store DX to 1100H (WORD), BH to 1104H, BL to 1105H, DI(AL) to 1106H"]

    StoreScan --> RedAlarm{"DI(AL) >= 1?"}
    RedAlarm -- Yes --> SetRed["AH = 02H (2 kHz)"]
    RedAlarm -- No --> ShiftAlarm{"BL >= 1?"}
    ShiftAlarm -- Yes --> SetShift["AH = 01H (1 kHz)"]
    ShiftAlarm -- No --> SetNorm["AH = 00H (Normal)"]
    SetRed --> SaveAlarm["Store AH to DS:1107H"]
    SetShift --> SaveAlarm
    SetNorm --> SaveAlarm

    SaveAlarm --> DivInit["AX = DX, BL = 00H"]
    DivInit --> SubLow["AL = AL - 08H"]
    SubLow --> LowBorrow{"CF == 1?"}
    LowBorrow -- No --> IncQ["BL = BL + 1"]
    LowBorrow -- Yes --> SubHigh["AH = AH - 1"]
    SubHigh --> HighBorrow{"CF == 1?"}
    HighBorrow -- No --> IncQ
    IncQ --> SubLow
    HighBorrow -- Yes --> RestoreRem["AL = AL + 08H"]
    RestoreRem --> SaveDiv["Store BL to DS:1102H, AL to DS:1103H"]
    SaveDiv --> Exit(["Halt: INT 28H / DOS INT 21H"])
```

---

## Sample Test Vector & Expected Output

### Input Buffer (`[32, 48, 64, 78, 85, 90, 92, 60]`)

| Address | Hex | Decimal | Equivalent RPM | Threshold Hit |
| :--- | :---: | :---: | :---: | :--- |
| `DS:1000H` | `20H` | `32` | 3,200 RPM | — |
| `DS:1001H` | `30H` | `48` | 4,800 RPM | — |
| `DS:1002H` | `40H` | `64` | 6,400 RPM | — |
| `DS:1003H` | `4EH` | `78` | 7,800 RPM | — |
| `DS:1004H` | `55H` | `85` | 8,500 RPM | Shift-light |
| `DS:1005H` | `5AH` | `90` | 9,000 RPM | Shift-light + Redline |
| `DS:1006H` | `5CH` | `92` | 9,200 RPM | Shift-light + Redline (**Peak**) |
| `DS:1007H` | `3CH` | `60` | 6,000 RPM | — |

### Expected Output Memory Dump (`DS:1100H – DS:110BH`)

```text
DS:1100H : 25 02 44 05 5C 03 02 02  |  00 FA 00 04
           └─┬─┘ │  │  │  │  │  │      │  └─┬─┘ └─ Pulse count  = 04H (4 cycles)
             │   │  │  │  │  │  │      │    └───── Delay reload = 00FAH (250, 2 kHz)
             │   │  │  │  │  │  │      └────────── Alarm pin    = 00H (low at rest)
             │   │  │  │  │  │  └───────────────── Alarm code   = 02H (2 kHz redline)
             │   │  │  │  │  └──────────────────── Redline cnt  = 02H (2 samples >= 9,000 RPM)
             │   │  │  │  └─────────────────────── Shift cnt    = 03H (3 samples >= 8,000 RPM)
             │   │  │  └────────────────────────── Peak RPM     = 5CH (92 -> 9,200 RPM)
             │   │  └───────────────────────────── Remainder    = 05H (5)
             │   └──────────────────────────────── Average RPM  = 44H (68 -> 6,800 RPM)
             └──────────────────────────────────── 16-bit Sum   = 0225H (549, little-endian)
```

> **Note on precision:** `549 / 8 = 68` with remainder `5`. Scaled by `100`, the stored integer average is **6,800 RPM**, corresponding to an exact arithmetic mean of **6,862.5 RPM** (`(68 + 5/8) × 100`). See [`docs/memory-map.md`](docs/memory-map.md) for 8 additional boundary and driving-profile vectors.

---

## Running the Project

### 1. Merlin 8086 Environment (Default Configuration)

- `src/telemetry.asm`: `ORG 0200H`, halts with `INT 28H`.
- `src/delay_alarm.asm`: `ORG 0300H`, halts with `INT 28H`.

**Steps:**
1. Assemble `src/telemetry.asm` and load it at `0200H` (and optionally `src/delay_alarm.asm` at `0300H`).
2. Populate `DS:1000H – DS:1007H` in Merlin's memory editor with `20 30 40 4E 55 5A 5C 3C`.
3. Execute from `0200H` and verify `DS:1100H – DS:1107H` reads `25 02 44 05 5C 03 02 02`.
4. Execute from `0300H` and verify `DS:1108H – DS:110BH` reads `00 FA 00 04`.

### 2. DOS / emu8086 Adaptation (`.COM` Executable)

1. Change `ORG 0200H` at the top of `src/telemetry.asm` to `ORG 100H`.
2. Replace `INT 28H` with:
   ```asm
   MOV AH, 4CH
   INT 21H
   ```
3. In **emu8086**, open **View → Memory**, navigate to `DS:1000`, enter `20 30 40 4E 55 5A 5C 3C`, run the program, and inspect `DS:1100`.

To preload sample bytes automatically inside the program, prepend these instructions before `MOV SI, 1000H`:

```asm
MOV BYTE PTR DS:[1000H], 20H
MOV BYTE PTR DS:[1001H], 30H
MOV BYTE PTR DS:[1002H], 40H
MOV BYTE PTR DS:[1003H], 4EH
MOV BYTE PTR DS:[1004H], 55H
MOV BYTE PTR DS:[1005H], 5AH
MOV BYTE PTR DS:[1006H], 5CH
MOV BYTE PTR DS:[1007H], 3CH
```

---

## Companion Alarm Hook (`src/delay_alarm.asm`)

| `DS:1107H` | Trigger | Delay Reload (`DX`) | Half-Period Target | Output Frequency |
| :---: | :--- | :---: | :---: | :---: |
| `00H` | Normal | `0000H` | — | Silent |
| `01H` | Shift-light | `01F4H` (`500`) | `500 µs` | **1 kHz** |
| `02H` | Redline | `00FAH` (`250`) | `250 µs` | **2 kHz** |

See [`docs/memory-map.md`](docs/memory-map.md) for the `10 MHz` clock calibration notes comparing the idealized `1 µs`/tick model (`01F4H` / `00FAH`) with bare-metal 8086 `LOOP` cycle counts (`0126H` / `0093H`).

---

## Roadmap (v2 Ideas)

- **Multi-gear road speed estimation:** Map `Peak RPM` and `Average RPM` against a lookup table of gear ratios and final-drive scaling factors.
- **Configurable thresholds:** Move `50H` and `5AH` into memory-mapped configuration registers (`DS:1010H – 1011H`) so different engine redlines can be tested without reassembling.

---

## License

This project is released under the [MIT License](LICENSE).

