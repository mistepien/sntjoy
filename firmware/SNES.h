#ifndef SNES_h
#define SNES_h

#define PORT_REG PORTD
#define DDR_REG  DDRD
#define PIN_REG  PIND

// =====================================================
// CPU-specific timing (robust / clone-friendly)
// =====================================================
#if (F_CPU == 1000000L)

  // target ~16–18 µs total period

  #define SNES_HIGH_D 4
  #define SNES_HIGH_T 0
  #define SNES_LOW_D  7
  #define SNES_LATCH_HIGH 12
  #define SNES_LATCH_LOW  6

#elif (F_CPU == 500000L)

  // scaled version (~18–20 µs total)

  #define SNES_HIGH_D 2
  #define SNES_HIGH_T 0
  #define SNES_LOW_D  3
  #define SNES_LATCH_HIGH 6
  #define SNES_LATCH_LOW  3

#else
  #error "Unsupported F_CPU"
#endif

// =====================================================

enum snes_state {
  SNES_CTL_ON = 0,  // The controller is connected
  SNES_BTN_SELECT = 1,
  SNES_BTN_START = 2,
  SNES_DPAD_UP = 3,
  SNES_DPAD_DOWN = 4,
  SNES_DPAD_LEFT = 5,
  SNES_DPAD_RIGHT = 6,
  SNES_BTN_A = 7,
  SNES_BTN_X = 8,
  SNES_BTN_B = 9,
  SNES_BTN_Y = 10,
  SNES_BTN_TL = 11,
  SNES_BTN_TR = 12
};

class SNESController {
private:
  byte _clockPin_bit;
  byte _strobePin_bit;
  byte _dataPin_bit;

  word shiftInSNES();

public:
  void begin(byte clockPin, byte strobePin, byte dataPin);
  word getState();
};

extern SNESController snes;

#endif