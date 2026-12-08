It compiles, but flash is at 96%. That's too close to the limit, so I'll check what's using the space, and fix the two warnings.

The biggest extra cost is turning a decimal number into text (about 1.1 KB), plus repeated text-building code. I'll trim those.

The new version passes all 44 game and sound scenarios. Now the screen comparison: every frame drawn by the old version against every frame drawn by the new one.

I cut the code from about 1,000 lines to 630 and went from 146 comment lines to about 50. The big `=====` header blocks are gone, replaced by short `// ---------- Screen ----------` style dividers.

**The screens are unchanged.** I drew every screen from both the old and new versions with the real screen library and compared them. All 20 screen layouts match exactly: same words, fonts and positions, including the Level/Score bar, "Set it down, please" and "Twist knob = no".

**The game also plays the same.** It passed all 44 simulated games, covering shake, twist, whack, losing, restarting, quitting and every sound. It compiles with no warnings, using 91% of flash and 69% of RAM.

**What changed:**
- **One screen function.** `showScreen()` replaces 11 separate screen functions. Each call lists its lines as *text, font, height*, so you can see what's on the screen right where it happens:
  ```cpp
  showScreen(F("Game Over"), FONT_MEDIUM, 26, scoreText(), FONT_MEDIUM, 54);
  ```
- **Simpler messages.** `say()` replaces four print functions and uses regular `String` text. The Serial Monitor messages are friendlier now, like `Prompt: SHAKE`, `Button: RED`, `Correct! Score: 3` and `Sound file missing: RED`.
- **Simpler WHACK.** The next button is picked by trying random buttons until it finds one that hasn't been hit yet.
- **Fewer pieces.** Screen-timing numbers are written right where they're used, and helpers merged where it made sense. The settings you'd tune (shake, twist, timing) are still named at the top, and the states are still the ones from your spec.

**One thing to know:** `String` makes the code easier to read but takes more flash, so flash went from 86% to 91%. That's plenty for this game, but it's getting full if you add a lot more later.

The file is saved as **reaction_game_beginner.ino**. Here's the full code:

```cpp
// SHAKE / TWIST / WHACK - reaction game for Arduino Uno
// Libraries to install: "U8g2" by oliver, "Encoder" by Paul Stoffregen
// Open the Serial Monitor at 9600 baud to see what the game is doing.
//
// Wiring
//   Buttons:   pin -> button -> GND       green D10, blue D12, red A0, yellow D8, clear D6
//   LEDs:      pin -> LED+, LED- -> GND   green D9,  blue D11, red D13, yellow D7, clear D5
//   Encoder:   A -> D3, B -> D2, COMMON -> GND.  LED: D4 -> 220 ohm -> LED+, LED- -> GND
//   Accelerometer and screen: SDA -> A4, SCL -> A5
//   Sound board: TX -> A1, RX -> A2, UG -> GND, Vin -> 5V, GND -> GND
//
// Sound files on the sound board (.WAV): SHAKE, TWIST, GREEN, BLUE, RED, YELLOW, CLEAR,
// CORRECT, LOSE, LEVELUP, WIN
//
// Text written as F("...") is kept in flash memory instead of RAM. The Uno only has
// 2 KB of RAM, so fixed text uses F() to save space.

#include <Wire.h>
#include <U8g2lib.h>
#include <Encoder.h>
#include <SoftwareSerial.h>

// Pins (buttons, LEDs and colors are listed in the same order)
const int BUTTON_PINS[] = {10, 12, A0, 8, 6};
const int LED_PINS[]    = {9, 11, 13, 7, 5};
const char* COLORS[]    = {"GREEN", "BLUE", "RED", "YELLOW", "CLEAR"};
const int NUM_BUTTONS   = sizeof(BUTTON_PINS) / sizeof(BUTTON_PINS[0]);
const int CLEAR_BUTTON  = 4;      // the clear button's place in the lists
const int ENCODER_A     = 3;
const int ENCODER_B     = 2;
const int KNOB_LED      = 4;
const int SOUND_RX      = A1;     // from the sound board's TX
const int SOUND_TX      = A2;     // to the sound board's RX
const int MPU_ADDRESS   = 0x68;   // accelerometer
const int OLED_ADDRESS  = 0x3C;   // screen

// Game rules
const int TASK_TIME[]   = {3000, 2000, 1000};   // ms per task on levels 1, 2, 3
const int MAX_LEVEL     = 3;
const int LEVEL_TARGET  = 10;                   // correct tasks to finish a level

// Shake (how far the acceleration is from resting, in m/s²)
const float SHAKE_THRESHOLD    = 13.0;   // a shake peak counts above this
const float SHAKE_REARM        = 6.5;    // the next peak counts only after dropping below this
const int SHAKE_PEAKS_REQUIRED = 2;      // peaks needed...
const int SHAKE_WINDOW_MS      = 600;    // ...within this many ms

// Twist
const int COUNTS_PER_REV        = 96;                         // one full turn of the knob
const int TWIST_COUNTS_REQUIRED = COUNTS_PER_REV * 60 / 360;  // 60 degrees = 16 counts

// Timing (ms)
const int DEBOUNCE_MS = 20;      // a press must last this long to count
const int RELEASE_MS  = 150;     // a release must last this long before the next press
const int PAUSE_MS    = 1000;    // pause after a correct answer
const int IDLE_MS     = 300;     // everything must be still this long before a prompt
const int SCREEN_MS   = 2000;    // how long the level and game over screens stay up
const int FAILED_MS   = 1500;    // how long "Level Failed" stays up

// true = print sensor values for the Serial Plotter instead of game messages
const bool DEBUG_SENSORS = false;

// Screen and fonts
U8G2_SSD1309_128X64_NONAME0_1_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);   // 2.42" OLED
const uint8_t* FONT_BIG    = u8g2_font_logisoso22_tr;
const uint8_t* FONT_MEDIUM = u8g2_font_helvB14_tr;
const uint8_t* FONT_SMALL  = u8g2_font_6x10_tr;

Encoder knob(ENCODER_A, ENCODER_B);
SoftwareSerial soundBoard(SOUND_RX, SOUND_TX);

enum State { INIT, CALIBRATE, NEW_GAME, SHOW_PROMPT, WAIT_FOR_INPUT, WHACK_LIGHT, WHACK_WAIT,
             SUCCESS, LEVEL_COMPLETE, WIN, FAILURE, GAME_OVER, RESTART_PROMPT, END };
State state = INIT;
unsigned long stateStart = 0;    // when the current state started

const char* PROMPTS[] = {"SHAKE", "TWIST", "WHACK"};
const char* PRAISE[]  = {"GREAT!", "NICE!", "YES!"};

// Game
int level = 1;
int score = 0;
int taskCount = 0;
String prompt = "";
unsigned long pauseTime = 0;     // how long to wait before the next prompt
bool askedPlayAgain = false;

// Buttons
bool buttonRaw[NUM_BUTTONS];           // last reading
bool buttonHeld[NUM_BUTTONS];          // held down (after debouncing)
unsigned long buttonChanged[NUM_BUTTONS];
int pressedButton = -1;                // button pressed this loop, -1 = none

// WHACK
bool whacked[NUM_BUTTONS];
int whackCount = 0;
int litButton = 0;

// Shake
float baseline = 9.81;           // resting acceleration, measured at startup
float deviation = 0;
float maxDeviation = 0;          // biggest deviation since the last debug print
bool shakeArmed = true;
int peakCount = 0;
unsigned long firstPeakTime = 0;
bool shaken = false;

// Twist
long knobCount = 0;
bool twisted = false;

// "Everything still" check
unsigned long stillSince = 0;
long knobAtStill = 0;

// Sound
bool soundPlaying = false;
String currentSound = "";
String nextSound = "";           // waiting to play after the current sound stops
unsigned long stopTime = 0;
String boardReply = "";
unsigned long lastDebugPrint = 0;

// Prints a game message to the Serial Monitor
void say(String message) {
  if (!DEBUG_SENSORS) Serial.println(message);
}

void goTo(State newState) {
  state = newState;
  stateStart = millis();
  stillSince = millis();         // restart the "everything still" timer
  knobAtStill = knobCount;
}

unsigned long timeInState() {
  return millis() - stateStart;
}

// ---------- LEDs and buttons ----------

void setButtonLeds(bool on) {
  for (int i = 0; i < NUM_BUTTONS; i++) digitalWrite(LED_PINS[i], on);
}

void allLedsOff() {
  setButtonLeds(false);
  digitalWrite(KNOB_LED, LOW);
}

// Debounces the buttons and sets pressedButton when a new press happens
void readButtons() {
  pressedButton = -1;
  for (int i = 0; i < NUM_BUTTONS; i++) {
    bool raw = digitalRead(BUTTON_PINS[i]) == LOW;     // LOW = pressed
    if (raw != buttonRaw[i]) {
      buttonRaw[i] = raw;
      buttonChanged[i] = millis();
    }
    unsigned long steady = millis() - buttonChanged[i];
    if (raw && !buttonHeld[i] && steady >= DEBOUNCE_MS) {
      buttonHeld[i] = true;
      pressedButton = i;
      say("Button: " + String(COLORS[i]));
    }
    if (!raw && buttonHeld[i] && steady >= RELEASE_MS) {
      buttonHeld[i] = false;
    }
  }
}

bool anyButtonHeld() {
  for (int i = 0; i < NUM_BUTTONS; i++) {
    if (buttonHeld[i]) return true;
  }
  return false;
}

// ---------- Screen ----------

// Draws one line of text, centered. y is where the bottom of the text goes (0-64).
void drawText(String text, const uint8_t* font, int y) {
  display.setFont(font);
  int x = (128 - display.getStrWidth(text.c_str())) / 2;
  display.drawStr(x, y, text.c_str());
}

// Shows a screen with up to 3 lines. Each line is: text, font, height.
void showScreen(String text1, const uint8_t* font1, int y1,
                String text2, const uint8_t* font2, int y2,
                String text3, const uint8_t* font3, int y3) {
  display.firstPage();
  do {
    drawText(text1, font1, y1);
    drawText(text2, font2, y2);
    drawText(text3, font3, y3);
  } while (display.nextPage());
}

// Same, with 2 lines
void showScreen(String text1, const uint8_t* font1, int y1,
                String text2, const uint8_t* font2, int y2) {
  showScreen(text1, font1, y1, text2, font2, y2, "", FONT_SMALL, 0);
}

String levelText() {
  return "Level " + String(level);
}

String scoreText() {
  return "Score " + String(score);
}

// Prompt screen: level and score along the top, then the command (and color for WHACK)
void showPrompt(String command, String color) {
  display.firstPage();
  do {
    display.setFont(FONT_SMALL);
    display.drawStr(0, 8, levelText().c_str());
    display.drawStr(128 - display.getStrWidth(scoreText().c_str()), 8, scoreText().c_str());
    display.drawHLine(0, 11, 128);
    if (color == "") {
      drawText(command, FONT_BIG, 49);
    } else {
      drawText(command, FONT_BIG, 38);
      drawText(color, FONT_MEDIUM, 60);
    }
  } while (display.nextPage());
}

// ---------- Accelerometer (shake) ----------

void writeRegister(int reg, int value) {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool accelerometerFound() {
  Wire.beginTransmission(MPU_ADDRESS);
  return Wire.endTransmission() == 0;
}

void setupAccelerometer() {
  writeRegister(0x6B, 0x80);     // reset
  delay(100);
  writeRegister(0x6B, 0x01);     // wake up
  writeRegister(0x1A, 4);        // smoothing filter (21 Hz)
  writeRegister(0x1C, 0x10);     // range +/- 8 g
}

// Total acceleration in m/s² (about 9.8 when resting)
float readAcceleration() {
  Wire.beginTransmission(MPU_ADDRESS);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  if (Wire.requestFrom(MPU_ADDRESS, 6) != 6) return baseline;   // no reading
  int16_t x = Wire.read() << 8;  x |= Wire.read();       // high byte, then low byte
  int16_t y = Wire.read() << 8;  y |= Wire.read();
  int16_t z = Wire.read() << 8;  z |= Wire.read();
  float scale = 9.80665 / 4096.0;            // 4096 counts = 1 g at +/- 8 g
  return sqrt(sq(x * scale) + sq(y * scale) + sq(z * scale));
}

// Measures the resting acceleration. Starts over if the device moves.
void calibrate() {
  bool moved = false;
  unsigned long seed = 0;
  do {
    if (moved) {
      showScreen(F("Hold still"), FONT_MEDIUM, 26, F("Set it down, please"), FONT_SMALL, 48);
    } else {
      showScreen(F("Hold still"), FONT_MEDIUM, 26, F("Calibrating..."), FONT_SMALL, 48);
    }
    delay(1000);
    float sum = 0;
    float lowest = 100;
    float highest = 0;
    for (int i = 0; i < 100; i++) {
      float a = readAcceleration();
      sum += a;
      lowest = min(lowest, a);
      highest = max(highest, a);
      seed = seed * 31 + (long)(a * 1000);   // sensor noise makes a good random seed
      delay(5);
    }
    baseline = sum / 100;
    moved = highest - lowest > 1.0;
    if (moved) say(F("Moved, calibrating again"));
  } while (moved);
  randomSeed(seed);
  Serial.print(F("Calibrated: "));
  Serial.println(baseline);
}

// SHAKE = 2 peaks above SHAKE_THRESHOLD within SHAKE_WINDOW_MS
void readShake() {
  deviation = fabs(readAcceleration() - baseline);
  maxDeviation = max(maxDeviation, deviation);
  if (!shakeArmed) {
    if (deviation < SHAKE_REARM) shakeArmed = true;
  } else if (deviation > SHAKE_THRESHOLD) {
    shakeArmed = false;
    if (peakCount == 0 || millis() - firstPeakTime > SHAKE_WINDOW_MS) {
      peakCount = 1;
      firstPeakTime = millis();
    } else {
      peakCount++;
    }
    if (peakCount >= SHAKE_PEAKS_REQUIRED) shaken = true;
  }
}

// ---------- Knob (twist) ----------

// TWIST = the knob turned 60 degrees either way since the prompt started
void readKnob() {
  knobCount = knob.read();
  twisted = abs(knobCount) >= TWIST_COUNTS_REQUIRED;
}

// Starts the shake and twist detection over (at the start of each prompt)
void resetInputs() {
  knob.write(0);
  knobCount = 0;
  twisted = false;
  peakCount = 0;
  shaken = false;
}

// True once nothing has moved for IDLE_MS (no shaking, no turning, no buttons held)
bool everythingStill() {
  bool knobMoved = abs(knobCount - knobAtStill) > 1;    // 1 count of jitter is OK
  if (deviation >= SHAKE_REARM || knobMoved || anyButtonHeld()) {
    stillSince = millis();
    knobAtStill = knobCount;
  }
  return millis() - stillSince >= IDLE_MS;
}

// ---------- Sound ----------
// To play RED.WAV the Arduino sends "PRED     WAV" (name padded to 8 letters).
// The board replies "play" when it starts, "done" when it ends, or "NoFile".

void sendSound(String name) {
  soundBoard.print("P" + name);
  for (int i = name.length(); i < 8; i++) soundBoard.print(" ");
  soundBoard.println("WAV");
  currentSound = name;
  soundPlaying = true;
}

void playSound(String name) {
  say("Sound: " + name);
  if (soundPlaying) {
    soundBoard.println("q");     // stop the sound that's playing first
    nextSound = name;            // updateSound() plays this once it has stopped
    stopTime = millis();
  } else {
    sendSound(name);
  }
}

// Reads the sound board's replies and plays a waiting sound
void updateSound() {
  while (soundBoard.available()) {
    char c = soundBoard.read();
    if (c != '\n') {
      if (boardReply.length() < 30) boardReply += c;
    } else {
      if (boardReply.indexOf("play") >= 0) soundPlaying = true;
      if (boardReply.indexOf("done") >= 0) soundPlaying = false;
      if (boardReply.indexOf("NoFile") >= 0) {
        soundPlaying = false;
        say("Sound file missing: " + currentSound);
      }
      boardReply = "";
    }
  }
  if (nextSound != "" && (!soundPlaying || millis() - stopTime > 100)) {
    sendSound(nextSound);
    nextSound = "";
  }
}

// ---------- Game events ----------

void onSuccess() {
  score++;
  taskCount++;
  allLedsOff();
  say("Correct! Score: " + String(score));
  if (taskCount < LEVEL_TARGET) playSound("CORRECT");   // the last one plays LEVELUP instead
}

void onFailure(String reason) {
  allLedsOff();
  say("Fail: " + reason);
  playSound("LOSE");
  showScreen(F("Level Failed"), FONT_MEDIUM, 26, reason, FONT_SMALL, 50);
  goTo(FAILURE);
}

void onLevelComplete() {
  say("Level " + String(level) + " complete");
  setButtonLeds(true);           // flash all buttons (turned off after 0.5 s)
  playSound("LEVELUP");
  showScreen(levelText(), FONT_MEDIUM, 18,
             F("Complete!"), FONT_MEDIUM, 38,
             scoreText(), FONT_SMALL, 58);
}

void onWin() {
  say("You win! Score: " + String(score));
  playSound("WIN");
  showScreen(F("YOU WIN!"), FONT_BIG, 34, scoreText(), FONT_MEDIUM, 60);
}

// ---------- Game flow ----------

void startLevel() {
  taskCount = 0;
  say("Level " + String(level) + ", time limit " + String(TASK_TIME[level - 1]) + " ms");
  showScreen(levelText(), FONT_BIG, 30, F("Get ready!"), FONT_MEDIUM, 58);
  pauseTime = SCREEN_MS;
  goTo(SHOW_PROMPT);
}

void startPrompt() {
  prompt = PROMPTS[random(3)];
  say("Prompt: " + prompt);
  setButtonLeds(false);
  digitalWrite(KNOB_LED, prompt == "TWIST");    // the knob lights up for TWIST
  if (prompt == "WHACK") {
    for (int i = 0; i < NUM_BUTTONS; i++) whacked[i] = false;
    whackCount = 0;
    goTo(WHACK_LIGHT);
  } else {
    playSound(prompt);                          // SHAKE.WAV or TWIST.WAV
    showPrompt(prompt + "!", "");
    resetInputs();
    goTo(WAIT_FOR_INPUT);
  }
}

// WHACK: light a random button that hasn't been hit yet
void lightNextButton() {
  do {
    litButton = random(NUM_BUTTONS);
  } while (whacked[litButton]);
  digitalWrite(LED_PINS[litButton], HIGH);
  say("Light: " + String(COLORS[litButton]));
  playSound(COLORS[litButton]);                 // GREEN.WAV, BLUE.WAV, ...
  showPrompt(F("WHACK!"), COLORS[litButton]);
}

void printSensors() {
  if (millis() - lastDebugPrint < 100) return;  // 10 times a second
  lastDebugPrint = millis();
  Serial.print("dev:");
  Serial.print(maxDeviation);
  Serial.print(",peaks:");
  Serial.print(peakCount);
  Serial.print(",knob:");
  Serial.println(knobCount);
  maxDeviation = 0;
}

void setup() {
  Serial.begin(9600);
  soundBoard.begin(9600);
  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(BUTTON_PINS[i], INPUT_PULLUP);
    pinMode(LED_PINS[i], OUTPUT);
  }
  pinMode(KNOB_LED, OUTPUT);
  allLedsOff();
  Wire.begin();
  Wire.setWireTimeout(25000, true);   // a loose wire can't freeze the game
  display.setI2CAddress(OLED_ADDRESS * 2);
  display.begin();
  say(F("Shake / Twist / Whack"));
}

void loop() {
  readButtons();
  readKnob();
  readShake();
  updateSound();
  if (DEBUG_SENSORS) printSensors();

  unsigned long timeLimit = TASK_TIME[level - 1];

  switch (state) {
    case INIT:
      if (accelerometerFound()) {
        setupAccelerometer();
        goTo(CALIBRATE);
      } else {
        say(F("Accelerometer not found. Check the wiring."));
        showScreen(F("Accelerometer"), FONT_SMALL, 16,
                   F("not found."), FONT_SMALL, 28,
                   F("Check the wiring."), FONT_SMALL, 50);
        delay(1000);
      }
      break;

    case CALIBRATE:
      calibrate();
      goTo(NEW_GAME);
      break;

    case NEW_GAME:
      level = 1;
      score = 0;
      say(F("New game"));
      startLevel();
      break;

    case SHOW_PROMPT: {
      bool still = everythingStill();           // check every loop
      if (still && timeInState() >= pauseTime) startPrompt();
      break;
    }

    case WAIT_FOR_INPUT:                        // SHAKE or TWIST
      if ((prompt == "SHAKE" && shaken) || (prompt == "TWIST" && twisted)) goTo(SUCCESS);
      else if (twisted) onFailure(F("Oops! You twisted."));
      else if (shaken) onFailure(F("Oops! You shook it."));
      else if (pressedButton != -1) onFailure(F("Oops! No buttons."));
      else if (timeInState() >= timeLimit) onFailure(F("Too slow!"));
      break;

    case WHACK_LIGHT:
      lightNextButton();
      goTo(WHACK_WAIT);
      break;

    case WHACK_WAIT:                            // only buttons count here
      if (pressedButton == litButton) {
        digitalWrite(LED_PINS[litButton], LOW);
        whacked[litButton] = true;
        whackCount++;
        if (whackCount == NUM_BUTTONS) goTo(SUCCESS);
        else goTo(WHACK_LIGHT);
      }
      else if (pressedButton != -1) onFailure(F("Oops! Wrong button."));
      else if (timeInState() >= timeLimit) onFailure(F("Too slow!"));
      break;

    case SUCCESS:
      onSuccess();
      if (taskCount >= LEVEL_TARGET) {
        onLevelComplete();
        goTo(LEVEL_COMPLETE);
      } else {
        showScreen(PRAISE[random(3)], FONT_BIG, 32, scoreText(), FONT_MEDIUM, 58);
        pauseTime = PAUSE_MS;
        goTo(SHOW_PROMPT);
      }
      break;

    case LEVEL_COMPLETE:
      if (timeInState() >= 500) setButtonLeds(false);     // end the flash
      if (timeInState() >= SCREEN_MS) {
        if (level < MAX_LEVEL) {
          level++;
          startLevel();
        } else {
          onWin();
          goTo(WIN);
        }
      }
      break;

    case WIN: {
      int blink = timeInState() / 250;          // blink the buttons 6 times
      if (blink < 12) {
        setButtonLeds(blink % 2 == 0);
      } else {
        setButtonLeds(false);
        goTo(RESTART_PROMPT);
      }
      break;
    }

    case FAILURE:
      if (timeInState() >= FAILED_MS) {
        say("Game over. Score: " + String(score));
        showScreen(F("Game Over"), FONT_MEDIUM, 26, scoreText(), FONT_MEDIUM, 54);
        goTo(GAME_OVER);
      }
      break;

    case GAME_OVER:
      if (timeInState() >= SCREEN_MS) goTo(RESTART_PROMPT);
      break;

    case RESTART_PROMPT:
      if (!askedPlayAgain) {
        if (everythingStill()) {                // wait until the player stops moving
          say(F("Play again? CLEAR = yes, twist = no"));
          showScreen(F("Play again?"), FONT_MEDIUM, 22,
                     F("Press CLEAR = yes"), FONT_SMALL, 44,
                     F("Twist knob = no"), FONT_SMALL, 58);
          digitalWrite(LED_PINS[CLEAR_BUTTON], HIGH);
          digitalWrite(KNOB_LED, HIGH);
          resetInputs();
          askedPlayAgain = true;
        }
      } else if (pressedButton == CLEAR_BUTTON) {
        say(F("Restart"));
        allLedsOff();
        askedPlayAgain = false;
        goTo(NEW_GAME);
      } else if (twisted) {
        say(F("Quit"));
        allLedsOff();
        showScreen(F("BYE!"), FONT_BIG, 30,
                   F("Press RESET"), FONT_SMALL, 46,
                   F("to play again"), FONT_SMALL, 58);
        goTo(END);
      }
      break;

    case END:                                   // press the Arduino's RESET button to play again
      break;
  }
}
```
