# STM32 CAN Bus Crash-Response Network with Real Bus Arbitration

A three-node CAN network built on STM32F4 "Black Pill" boards and MCP2515 CAN controllers.
A crash detected by an accelerometer makes two other ECUs answer **at the same bit time**,
so their frames are resolved by genuine CAN bit-wise arbitration. The losing node reads the
MCP2515 `MLOA` (Message Lost Arbitration) flag to prove it lost, and the crash ECU records
the arrival order and timing of both replies with microsecond resolution.

## System overview

```mermaid
flowchart LR
    subgraph N2["Node 2 · Crash ECU"]
        IMU[MPU6050<br/>I2C] --> MCU2[STM32F4]
    end
    subgraph N3["Node 3 · Hazard lights"]
        MCU3[STM32F4] --> LED3[4x WS2812<br/>TIM4 PWM + DMA]
    end
    subgraph N1["Node 1 · Door lock panel"]
        BTN[Console button] --> MCU1[STM32F4] --> LED1[Red / green LEDs]
    end
    MCU2 <-->|SPI| C2[MCP2515 + TJA1050]
    MCU3 <-->|SPI| C3[MCP2515 + TJA1050]
    MCU1 <-->|SPI| C1[MCP2515 + TJA1050]
    C1 ===|CAN_H / CAN_L · 125 kbit/s| C2 ===|CAN_H / CAN_L| C3
```

The bus is terminated with 120 Ω at the two physical ends (Node 1 and Node 3); the
termination jumper on Node 2 (middle of the bus) is removed. All nodes share a common ground.

## CAN messages

| ID | Name | Sender | Receivers | Payload |
|---|---|---|---|---|
| `0x001` | `CRASH_EVENT` | Node 2 | Node 1, Node 3 | `[0]` magic `0xC5`, `[1]` sequence, `[2..3]` peak deceleration (mg, int16) |
| `0x010` | `HAZARD_STATUS` | Node 3 | Node 2 | `[0]` `0x99` = hazard lights on, `[1]` sequence |
| `0x015` | `UNLOCK_STATUS` | Node 1 | Node 2 | `[0]` `0x88` = doors unlocked, `[1]` sequence |
| `0x7FF` | `BUS_FILLER` | Node 2 | none | 8 bytes, lowest possible priority |

Each node uses the MCP2515 hardware acceptance filters, so the MCU only sees frames
addressed to it. All identifiers live in [`common/can_protocol.h`](common/can_protocol.h).

## How arbitration is forced

Arbitration only happens when **two different nodes** start a frame at the same time.
Two replies triggered by the same event would normally be a few hundred microseconds
apart, so the first one would simply find an idle bus. The crash ECU therefore keeps the
bus busy while the replies are being prepared:

```
Bus:     | CRASH_EVENT 0x001 | BUS_FILLER 0x7FF (~1 ms)  | 0x010 wins | 0x015 | filler ...
Node 3:                      ^ RX ... TXREQ set (waits)  ^ starts SOF, wins
Node 1:                      ^ RX ...... TXREQ set (waits)^ starts SOF, loses at ID bit 2 -> MLOA
```

1. Node 2 loads `CRASH_EVENT` (TX priority 3) and two `BUS_FILLER` frames (TX priority 0)
   into its three TX buffers and starts all of them with one `RTS` instruction.
2. Node 1 and Node 3 receive `CRASH_EVENT` and queue their status replies while the first
   `BUS_FILLER` is still on the bus. A node waiting for the bus to become idle does not lose
   arbitration; it just waits.
3. When the filler ends, both replies (and the next filler) start with the same SOF bit.
   `0x010` and `0x015` differ first at ID bit 2, where `0x010` sends a dominant `0`
   and `0x015` sends a recessive `1`. Node 1 reads back a dominant bit, stops
   transmitting and sets `MLOA`. The MCP2515 retransmits `0x015` automatically once the
   bus is free.
4. The filler always loses, so it never delays a real message.

## Nodes

### Node 2: Crash detection ECU (`node2_crash_ecu/`)
- MPU6050 configured explicitly: ±2 g, DLPF ≈ 94 Hz, 200 Hz sample rate; `WHO_AM_I` is read at start-up.
- A 64-sample baseline is taken at power-up, so detection works on the change in acceleration and not the mounting angle.
- Two-stage detector sampled every 5 ms: below **−500 mg** arms it, below **−1000 mg** within 30 ms confirms the crash.
- Automatically recovers the I2C bus after 5 consecutive read errors.
- Measures when each reply arrives (DWT cycle counter) and shows the result on PC13.

### Node 3: Hazard lights (`node3_hazard_lights/`)
- 4 × WS2812 driven by TIM4 CH1 PWM with DMA. Bit timing (800 kHz, T1H 0.8 µs, T0H 0.4 µs) is computed from the actual timer clock, so it stays correct if the system clock changes.
- The DMA-complete callback stops the transfer, so the CPU is free while LEDs update.
- Daytime running light in normal state. On a crash it plays an amber sweep 12 times, built as a non-blocking state machine so CAN is serviced during the animation.

### Node 1: Door lock panel (`node1_lock_panel/`)
- Red = locked, green = unlocked; console button on PB10 with non-blocking debounce.
- Unlocks on `CRASH_EVENT`, replies with `UNLOCK_STATUS` and reports whether it lost arbitration.

### Shared code (`common/`)
| File | Purpose |
|---|---|
| `mcp2515.c/.h` | Register-level MCP2515 driver: reset, bit timing computed from crystal and bit rate, mode switching with verification, hardware filters, per-buffer TX priority, simultaneous RTS, `TXBnCTRL` access, error counters |
| `status_responder.c/.h` | Sends a reply and watches `TXB0CTRL` until it is on the bus, recording `MLOA`, `TXERR` and latency |
| `status_led.h` | Non-blocking blink patterns |
| `dwt_timer.h` | Microsecond timestamps and short delays from the Cortex-M4 cycle counter |
| `can_protocol.h` | IDs, payload layout and timing constants |

## Status indicators (on-board LED, PC13)

| Node | Pattern | Meaning |
|---|---|---|
| All | 3 slow flashes at power-up | MCP2515 is in normal mode, filters set |
| All | Continuous fast flashing | Initialisation failed (MCP2515 or MPU6050) |
| Node 2 | On for 2 s after a crash | `0x010` arrived before `0x015` |
| Node 2 | 10 fast flashes | Replies arrived in the wrong order |
| Node 2 | 5 slow flashes | A reply did not arrive within 100 ms |
| Node 3 | On for 2 s | Reply sent without losing arbitration |
| Node 1 | 3 flashes | Reply **lost arbitration** (`MLOA` was set), which is expected |

Detailed counters (`g_node1`, `g_node2`, `g_node3`) can be watched live in
STM32CubeIDE → *Live Expressions*: arbitration won/lost counts, reply latency, gap between
the two replies in µs, peak deceleration, I2C errors, and the MCP2515 `TEC`/`REC`/`EFLG` registers.

## Hardware

| Part | Qty | Notes |
|---|---|---|
| STM32F401/F411 "Black Pill" | 3 | Node 3 runs at 100 MHz; on an F401, set it to 84 MHz in CubeMX (the WS2812 driver adapts automatically) |
| MCP2515 + TJA1050 module | 3 | Crystal frequency is set by `MCP2515_OSC_HZ` (default 8 MHz) |
| MPU6050 module | 1 | I2C1, 100 kHz |
| WS2812 LEDs | 4 | Data on TIM4 CH1 |
| LEDs, 330 Ω resistors, push button | | Node 1 lock indicator and console button |

SPI runs in mode 0 at 4 MHz (Node 1/2, 16 MHz HSI) and 6.25 MHz (Node 3), below the
MCP2515's 10 MHz limit.

## Building

Each `nodeX_*/` folder contains the user code of one STM32CubeIDE project.

1. Create (or open) the STM32CubeIDE project for the node.
2. Copy `Core/Src` and `Core/Inc` from this repo into the project. User code is kept inside
   `USER CODE BEGIN/END` blocks so CubeMX regeneration preserves it.
3. Add the `common/` folder to the project, add it to the include paths, and include its
   `.c` files in the build.
4. In CubeMX, set the SPI1 prescaler to `/4` on Node 1 and Node 2.
5. If your MCP2515 modules use a 16 MHz crystal, define `MCP2515_OSC_HZ=16000000`.
   All nodes must use the same `MCP2515_BITRATE`.

## Limitations and possible next steps

- The thresholds suit a tabletop demo (shaking the board). A real crash sensor would use
  higher ranges (±16 g), filtering across several axes and a calibrated crash pulse model.
- The MCP2515 `INT` pin is wired to PA3 but the firmware polls with `READ STATUS`;
  switching to interrupt-driven reception would lower reply latency further.
- No bus-off recovery strategy beyond monitoring `TEC`/`REC`/`EFLG`.
