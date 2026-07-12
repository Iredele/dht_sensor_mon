# Temperature & Humidity Monitor — Refactoring Exercise

## What this is
A bare-metal firmware codebase for a temperature/humidity monitor with UART logging.
It works, but it was written quickly and never cleaned up.

Your job is to refactor it into a well-structured, robust application.

---

## What the application does
- Reads a DHT22 sensor every 2 seconds
- Logs readings to UART every 5 seconds
- Triggers an alarm (LED + UART message) if thresholds are breached
- Blinks a heartbeat LED when no alarm is active
- Accepts UART commands: `LOG ON`, `LOG OFF`, `STATUS`, `RESET`

---

## Problems to find and fix

Here are the categories of issues present in the code.
Try to find them yourself before reading the hints.

### 1. Blocking calls
- `uart_send_char()` spins waiting for TXNE
- `uart_read_char()` spins waiting for RXNE
- `read_dht22()` uses multiple busy-wait loops
- **Impact**: the main loop stalls entirely while any of these run

### 2. No subsystem separation
- Everything lives in `main.c` — sensor, comms, alarm, LED, logging
- Functions reach into each other's state directly
- No clear ownership of hardware peripherals

### 3. Global state everywhere
- All state is `extern` in the header, accessible from anywhere
- No encapsulation — any function can corrupt any variable

### 4. No error handling or retry logic
- Sensor failures are printed and silently ignored
- No consecutive-failure tracking
- No distinction between transient and permanent faults

### 5. Alarm logic is fragile
- Alarm state is a bare `int`, not a typed state
- Alarm and LED are coupled — alarm logic directly drives the LED register
- No debounce / hysteresis on thresholds (noisy readings flip alarm on/off)

### 6. Logging is confused
- `log_write()` sends to UART immediately AND copies to a buffer
- `flush_log()` just resets the buffer index — data already sent
- Buffer overflow silently drops data

### 7. Command parser is brittle
- `strcmp` on raw buffer with no length guard
- No handling of partial commands or garbage input

### 8. Magic numbers
- Raw register addresses, bit positions, and timing constants scattered inline
- No named constants for LED pins, UART bits, etc.

---

## Suggested refactoring structure

```
src/
├── main.c                  # Only init + super loop
├── scheduler.c / .h        # Soft timer tick
├── subsystems/
│   ├── sensor.c / .h       # DHT22 read, state machine, error tracking
│   ├── comms.c / .h        # UART TX queue, RX parser state machine
│   ├── alarm.c / .h        # Threshold logic, hysteresis, alarm state
│   ├── logger.c / .h       # Ring buffer, drain to comms subsystem
│   └── led.c / .h          # LED patterns, heartbeat, alarm blink
├── hal/
│   ├── uart_hal.c / .h     # Non-blocking UART using ring buffers + IRQ
│   ├── dht_hal.c / .h      # DHT22 low-level bit-bang (IRQ or timer-based)
│   └── gpio_hal.c / .h     # GPIO abstraction
└── config.h                # All thresholds, intervals, pin definitions
```

---

## Goal

After refactoring:
- `main()` should only call `init()` and `subsystem_x_run()` functions
- No subsystem should block
- No global variables visible outside their own `.c` file
- Sensor failures should be tracked and escalated after N consecutive failures
- Alarm should have hysteresis (e.g. temp must drop 2°C below threshold to clear)
- UART TX should be interrupt-driven via a ring buffer
- Each subsystem should be independently testable on a host machine