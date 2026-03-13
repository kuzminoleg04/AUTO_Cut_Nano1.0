# AUTO_Cut_Nano 2.0 (Arduino Nano)

Auto-cut controller that measures length with an encoder wheel and automatically stops the motor + triggers a cutter relay when the target length is reached.

## Main features

- Target length in cm (`targetCM`)
- Optional pieces counter (`targetPieces`): `0` = infinite
- Adjustable cut time (`cutTimeSec`)
- Pause automatically when pieces are finished
- More reliable encoder reading (interrupt + full-step quadrature decoder)

## Wiring (Arduino Nano)

**Inputs (use `INPUT_PULLUP`, buttons connect to GND when pressed):**

- Encoder A: `D2` (`pinA`)
- Encoder B: `D3` (`pinB`)
- UP: `D4`
- DOWN: `D5`
- RESET: `D8`
- HOLD (mode): `D9`

**Outputs:**

- Cutter relay: `D10` (`relayPin`)  
  `HIGH` = relay ON during cutting
- Motor enable: `D11` (`motorPin`)  
  `HIGH` = motor ON, `LOW` = motor OFF during cutting
- Status LED: `D12` (`ledPin`)  
  ON while cutting

**LCD (I2C 16x2, default address `0x27`):**

- SDA = `A4`, SCL = `A5`, plus 5V and GND

## How it works

- While running, the LCD shows the target length and the measured length.
- When `NOW >= targetCM` and not paused:
  - motor OFF (`D11=LOW`)
  - relay ON (`D10=HIGH`) for `cutTimeSec`
  - relay OFF, wait ~1s, then motor ON and reset encoder count
- If `targetPieces > 0`, it decrements remaining pieces and pauses at 0.

## Encoder notes / calibration

- `wheelDiameterMM` and the `20.0` in `mmPerPulse = (pi*diameter)/20.0` must match your wheel + encoder pulses per revolution.
- If direction is backwards, set `encoderInvertDirection = true`.
- If you only have one encoder signal wire, set `encoderUseQuadrature = false`.
- If you still see noise, increase `encoderMinEdgeUs` a little.

## Files

- `AUTO_Cut_Nano2.0.ino` (current)
- `AUTO_Cut_Nano1.0.ino` (older)
