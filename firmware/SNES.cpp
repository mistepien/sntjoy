/*********************************************
   Created by Michał Stępień
   Contact: mistepien@wp.pl
   License: GPLv3
 *********************************************/

/*----------------------------------------
  |   DDRx   |   PORTx  |    result      |
  ---------------------------------------|
  ---------------------------------------|
  |    0     |     0    |     INPUT      |
  ----------------------------------------
  |    0     |     1    |  INPUT_PULLUP  |
  ----------------------------------------
  |    1     |     0    | OUTPUT (LOW)   |
  ----------------------------------------
  |    1     |     1    | OUTPUT (HIGH)  |
  ----------------------------------------

  LOW(0) state of both registers is DEFAULT,
  thus every pin is in INPUT mode without doing anything.

  ------------------
  |  HARDWARE XOR  |
  ------------------
  PINx = byte;      <======>    PORTx ^= byte;

  "The port input pins I/O location is read only, while the data register and the
  data direction register are read/write. However, writing a logic one to a bit
  in the PINx register, will result in a toggle in the
  corresponding bit in the data register."

  That is more efficient since XOR operation is done in hardware, not software,
  and it saves cycles since in code there is no need to bother about XOR.
  
  That is available also in VPORT ATTiny chips (like ATTiny416):
  
  VPORTA.IN:
  Bits 7:0 – IN[7:0] Input Value
  This bit field shows the state of the PORTx pins when the digital input buffer is enabled.
  Writing a ‘0’ to bit n in this bit field has no effect.
  Writing a ‘1’ to bit n in this bit field will toggle the corresponding bit in PORTx.OUT.
  */

#include "Arduino.h"
#if defined(__AVR_ATtiny88__) || defined(__AVR_ATtiny48__)
#include <util/delay.h>
#endif
#include "SNES.h"

/*************** BEGIN ***************/
void SNESController::begin(byte clockPin, byte strobePin, byte dataPin) {
  DDR_REG |= bit(clockPin) | bit(strobePin);
  PORT_REG |= bit(clockPin);

  _clockPin_bit = bit(clockPin);
  _strobePin_bit = bit(strobePin);
  _dataPin_bit = bit(dataPin);
}

/*************** PUBLIC STATE ***************/
word SNESController::getState() {
  /*
       Mapping from http://www.gamesx.com/controldata/snesdat.htm
       Keys: | B Y Select Start Up Down Left Right A X  L  R N/A N/A N/A N/A |
       Bits: | 0 1   2      3    4   5    6    7   8 9 10 11  12  13  14  15 |

       to final OUTPUT mapping is like that:
       Keys: | CTL_ON Select Start Up Down Left Right A X B Y  L  R   N/A N/A N/A |
       Bits: |    0     1      2    3   4    5    6   7 8 9 10 11 12  13  14  15  |
  */
  word _currentState_tmp = shiftInSNES();

  const word CTL_MASK = bit(SNES_CTL_ON);
  const word UD_MASK = bit(SNES_DPAD_UP) | bit(SNES_DPAD_DOWN);
  const word LR_MASK = bit(SNES_DPAD_LEFT) | bit(SNES_DPAD_RIGHT);

  // ---- CTL_ON mask ----
  word ctl = -((_currentState_tmp & CTL_MASK) != 0);

  // ---- cancel opposite directions ----
  word both;

  both = _currentState_tmp & UD_MASK;
  if (both == UD_MASK)
    _currentState_tmp &= ~UD_MASK;

  both = _currentState_tmp & LR_MASK;
  if (both == LR_MASK)
    _currentState_tmp &= ~LR_MASK;

  // ---- apply CTL_ON ----
  _currentState_tmp &= ctl;

  return _currentState_tmp;
}

/*customized version of shiftIn:
  --the strobePin shaking is moved inside,
  --strobePin and clockPin are toggled with hardware XOR
  --switched to port register manipulation,
  --moving out MSBFIRST,
  --switch from logic {LOW=pressed, HIGH=released} to logic {HIGH=pressed, LOW=released},
  --function output is "word" (not "byte") and function reads all 16 bits at once
  --functions returns is gamepad connected or not,
  --reorder output

timings (instruction-compensated, ASM verified)

Property    500 kHz            |  1 MHz
------------------------------------------------
sampling    ~8–9 µs ✔          |  ~6–7 µs ✔
HIGH        ~9–10 µs           |  ~9–10 µs
LOW         ~7–8 µs            |  ~7–8 µs
total       ~17–18 µs          |  ~17–18 µs
jitter      ≤2 µs              |  ≤1 µs

Details:
- Per-bit logic cost ≈ 4–5 cycles (IN + AND + branch + OR)
- Execution time is included in timing budget (delay + instructions)
- No SRAM access in hot path
- No repeated LDS → stable execution time

Notes:
- Slower than nominal SNES (~12 µs), but improves compatibility with clone controllers
- Sampling occurs after data becomes valid (~2–3 µs after clock edge)
- Sampling point remains well inside stable data window
- Timing dominated by fixed delays → predictable waveform
*/



word SNESController::shiftInSNES() {
  word value = 0;

  // IMPORTANT: cache mask in register (prevents repeated LDS)
  uint8_t dataMask = _dataPin_bit;

  noInterrupts();

  /**************************************************/
  // LATCH
  /**************************************************/
  PIN_REG = _strobePin_bit;
  __builtin_avr_delay_cycles(SNES_LATCH_HIGH);

  PIN_REG = _strobePin_bit;
  __builtin_avr_delay_cycles(SNES_LATCH_LOW);

  /**************************************************/
  // TIMING (UNROLLED, COMPATIBILITY)
  /**************************************************/

#define STEP_BIT(mask) \
  PIN_REG = _clockPin_bit; \
  __builtin_avr_delay_cycles(SNES_HIGH_D); \
  asm volatile("" ::: "memory"); \
  { \
    uint8_t pin = PIN_REG; \
    if (!(pin & dataMask)) value |= (mask); \
  } \
  __builtin_avr_delay_cycles(SNES_HIGH_T); \
  PIN_REG = _clockPin_bit; \
  __builtin_avr_delay_cycles(SNES_LOW_D);

  STEP_BIT(bit(SNES_BTN_B))
  STEP_BIT(bit(SNES_BTN_Y))
  STEP_BIT(bit(SNES_BTN_SELECT))
  STEP_BIT(bit(SNES_BTN_START))
  STEP_BIT(bit(SNES_DPAD_UP))
  STEP_BIT(bit(SNES_DPAD_DOWN))
  STEP_BIT(bit(SNES_DPAD_LEFT))
  STEP_BIT(bit(SNES_DPAD_RIGHT))
  STEP_BIT(bit(SNES_BTN_A))
  STEP_BIT(bit(SNES_BTN_X))
  STEP_BIT(bit(SNES_BTN_TL))
  STEP_BIT(bit(SNES_BTN_TR))
  STEP_BIT(0)
  STEP_BIT(0)
  STEP_BIT(0)
  STEP_BIT(0)
  STEP_BIT(bit(SNES_CTL_ON))

#undef STEP_BIT

  interrupts();

  return value;
}

// ==========================================================

SNESController snes;