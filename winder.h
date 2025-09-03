// Begin of the begining

#define DIR 4     // PIN for direction GREEN
#define PUL 33    // 32 // PIN for PUL (STEP)  BLUE
#define MOTOR 25  // PIN for PWM out for motor

#define FORWARD 1
#define BACKWARD 0

#define VOLTAGEpin 34
#define JOYSTICKpin 35
#define TIMER_BIT 8
#define BASE_FREQ 20000

#define ENC_ctrl 13  // Hand encoder
#define ENC_dir 14   // Hand encoder direction
#define ENC_push 12  // Hand encoder direction

#define ENC_coil_ctrl 17  // Coil encoder
#define ENC_coil_dir 16   // Coil encoder direction

#define pHome 15    // pin HOME point
#define PIDdt 1000  // Time delay for PID in millis

#define UP 1  // For joystik
#define DOWN 2
#define LEFT 3
#define RIGHT 4
#define PUSH 5
#define NOTHING 0

#define EEPROM_SIZE 14
#define dFiberAddr 1          // address of dFiber varible in EEPROM - float, 4 bytes 1-4
#define lengthEndAddr 5       // address of lenthEnd varible in EEPROM - int16_t, 2 bytes 5-6
#define lCoilAddr 7           // address of lCoil varible in EEPROM - byte 1 byte 7
#define dCoilAddr 8           // address of dCoil varible in EEPROM - byte 1 byte 8
#define coilEncoderIPRAddr 9  // address of coilEncoderIPR varible in EEPROM - int16_t 2 byte 9-10
#define stepperIPRAddr 11     // address of stepperIPR varible in EEPROM - int16_t 2 byte 11-12
#define shaftStepAddr 13      // address of shaftStep varible in EEPROM - byte? 1 byte 13

#include <EEPROM.h>
#include <Wire.h>         // Only needed for Arduino 1.6.5 and earlier
#include "SSD1306Wire.h"  // legacy: #include "SSD1306.h"
// #include "esp32-hal-ledc.h"

SSD1306Wire display(0x3c, 21, 22);  // ADDRESS, SDA, SCL

int coilSpeed = 0;
int count = 0, stepCount = 0;
int countsForSpeed = 0;
int layer = 1;
int encContrFlag = 0;
byte direction = 0;
int Delay = 250;

float voltage, length = 0;
int jPos;
bool jFlag = false;
int8_t STAGE = 1;  // MENU
int8_t activePunkt = 1;
int8_t page = 1;

float dFiber = 0.24;           // diametr of fiber
byte lCoil = 175;              // length of coil
byte dCoil = 100;              // Diametr of coil
int16_t coilEncoderIPR = 100;  // impuls per rate of coil encoder
int16_t stepperIPR = 400;      // impuls per rate of stepper motor
byte shaftStep = 8;            // mm per rate stepper shaft
uint8_t coilType = 1;          // 0 - Пряма, 1 -  Конусна
int16_t lengthEnd = 10000;     // Довжина намотки в метрах
float lengthEnd_km;            // Довжина намотки в кілометрах
float stepsPerRate;
float countsPerStep_f;
int countsPerStep_i;
float tail = 0;
uint32_t stepsInLayer;  // 175mm/0.2*10

volatile int motorPWM = 100;
volatile int encCoilCount = 0;
volatile int forStepCount = 0;

int f;
boolean lock = false;
boolean AUTO = false;
unsigned long lastMillis = 0;

float arrVolt[10] = { 24, 24, 24, 24, 24, 24, 24, 24, 24, 24 };
float sum = 0;

float avrgVolt(float data) {
  sum = 0;
  for (int i = 1; i < 10; i++) {
    arrVolt[i - 1] = arrVolt[i];
    sum = sum + arrVolt[i];
  }
  arrVolt[9] = data;
  sum += data;
  return sum / 10;
}

void speedSet(uint8_t pin, uint32_t value) {
  ledcWrite(pin, value);
}

void ENC_control() {
  if (!digitalRead(ENC_dir)) encContrFlag = 1;
  else encContrFlag = -1;
  if (!digitalRead(ENC_push)) encContrFlag = encContrFlag * 10;
  //Serial.println(encContrFlag);
}

void Coil_control() {
  if (!digitalRead(ENC_coil_dir)) {
    encCoilCount++;
    forStepCount++;
  } else {
    encCoilCount--;
    forStepCount--;
  }
  //Serial.println(encCoilCount);
}
void makeStep() {
  digitalWrite(PUL, HIGH);
  delayMicroseconds(300);  // було 150
  digitalWrite(PUL, LOW);
  delayMicroseconds(300);  // було 150
}

void PrintAll() {
  Serial.print("Bat=");
  Serial.print(voltage);
  Serial.print(", Layer=");
  Serial.print(layer);
  Serial.print(", Coil Speed=");
  Serial.print(coilSpeed);
  Serial.print(", PWM=");
  Serial.print(motorPWM);
  Serial.print(", stepCount=");
  Serial.print(stepCount);
  Serial.print(", Direction=");
  Serial.print(direction);
  Serial.print(", StepsInLayer=");  //
  Serial.print(stepsInLayer);
  Serial.print(", forStepCount=");  //forStepCount
  Serial.print(forStepCount);
  Serial.println();
}
void loadEEPROM() {
  byte ctrlByte;
  ctrlByte = EEPROM.read(0);
  if (ctrlByte != 111) return;
  EEPROM.get(dFiberAddr, dFiber);
  EEPROM.get(lengthEndAddr, lengthEnd);
  EEPROM.get(lCoilAddr, lCoil);
  EEPROM.get(dCoilAddr, dCoil);
  EEPROM.get(coilEncoderIPRAddr, coilEncoderIPR);
  EEPROM.get(stepperIPRAddr, stepperIPR);
  EEPROM.get(shaftStepAddr, shaftStep);
}
void saveEEPROM() {
  EEPROM.write(0, 111);
  EEPROM.put(dFiberAddr, dFiber);
  EEPROM.put(lengthEndAddr, lengthEnd);
  EEPROM.put(lCoilAddr, lCoil);
  EEPROM.put(dCoilAddr, dCoil);
  EEPROM.put(coilEncoderIPRAddr, coilEncoderIPR);
  EEPROM.put(stepperIPRAddr, stepperIPR);
  EEPROM.put(shaftStepAddr, shaftStep);
  EEPROM.commit();
}
void calculate() {
  stepsPerRate = (float)dFiber / ((float)shaftStep / stepperIPR);
  stepsInLayer = (uint32_t)lCoil / dFiber * stepsPerRate;
  countsPerStep_f = coilEncoderIPR / stepsPerRate;
  countsPerStep_i = (int)countsPerStep_f;
  tail = countsPerStep_f - countsPerStep_i;
}
void calcStep() {
  // Serial.print("forStepCount=");
  // Serial.print(forStepCount);
  tail += countsPerStep_f - (int)countsPerStep_f;   // додаємо десятичну частку до хвостику
  tail -= (int)tail;                                // віднімаємо цілу частину хвостика
  countsPerStep_i = (int)(countsPerStep_f + tail);  // додаємо до первинного значення хвостик
  forStepCount -= countsPerStep_i;                  // віднімаємо від загальної кількості импульсів кількість імпульсів на крок

  length = length + (dCoil + layer * dFiber * 2) * M_PI / stepsPerRate / 1000;  // обчислення довжини намотаного волокна в метрах
  stepCount++;                                                                  // додаємо кількість кроків
  if (stepCount == stepsInLayer) {                                              // перевіряємо чи закінчився шар
    direction = !direction;                                                     // змінюємо напрям руху каретки
    digitalWrite(DIR, direction);
    layer++;  // додаємо шар
    stepCount = 0;
    if ((layer % 2 != 0) & (coilType == 1)) stepsInLayer += stepsPerRate * 3;  // Якщо котушка конусна, на кожному непарному шарі додаємо три оберти
  }
}
int MyanalogRead() {
  uint16_t jp[10];
  uint16_t sum, avrg;
  for (int8_t i1 = 0; i1 < 10; i1++) {
    jp[i1] = analogRead(JOYSTICKpin);
    sum += jp[i1];
  }
  avrg = (uint16_t)sum / 10;
 // Serial.println(avrg);
  switch (avrg) {
    case 2000 ... 2500:
      {  // UP
        sum = UP;
        break;
      }
    case 100 ... 500:
      {  // DOWN
        sum = DOWN;
        break;
      }
    case 2501 ... 3000:
      {  // LEFT
        sum = LEFT;
        break;
      }
    case 1400 ... 1900:
      {  // RIGHT
        sum = RIGHT;
        break;
      }
    case 3001 ... 3500:
      {  // PUSH
        sum = PUSH;
        break;
      }

    default:
      sum = NOTHING;
      break;
  }
  /*
   Serial.print(sum);
   Serial.print(", ");
   Serial.println(avrg);
   */
  return sum;
}

void ESCsetup() {
  speedSet(MOTOR, 200);
  delay(2000);
  speedSet(MOTOR, 100);
}

void setup() {
  bool SetupMenu = false;
  Serial.begin(115200);

  EEPROM.begin(EEPROM_SIZE);
  loadEEPROM();

  ledcAttach(MOTOR, 400, 8);

  display.init();
  display.flipScreenVertically();
  display.setFont(ArialMT_Plain_24);

  pinMode(DIR, OUTPUT);
  pinMode(PUL, OUTPUT);
  pinMode(pHome, INPUT_PULLUP);

  pinMode(ENC_dir, INPUT_PULLUP);
  pinMode(ENC_ctrl, INPUT_PULLUP);
  pinMode(ENC_push, INPUT_PULLUP);

  pinMode(ENC_coil_dir, INPUT_PULLUP);
  pinMode(ENC_coil_ctrl, INPUT_PULLUP);

  attachInterrupt(ENC_ctrl, ENC_control, RISING);        // енкодер керування
  attachInterrupt(ENC_coil_ctrl, Coil_control, RISING);  // енкодер котушки

  Serial.println();
  Serial.println("Ready!");

  display.drawString(0, 2, "OptoMachine");
  display.drawString(0, 35, "Ver 2.0");
  display.display();

//  if (MyanalogRead() == PUSH) {
    // display.clear();
    // display.drawString(0, 2, "Calibration");
    // display.drawString(0, 35, "ESC");
    // display.display();
    ESCsetup();
 // } else delay(2000);

  if (MyanalogRead() == PUSH) {
    SetupMenu = true;
    display.clear();
    display.drawString(0, 2, "SetUp");
    display.drawString(0, 35, "Menu");
    display.display();
    delay(1000);
  }

  encContrFlag = 0;
  while (SetupMenu) {
    jPos = MyanalogRead();
    //Serial.println(jPos);
    if (!jFlag)
      switch (jPos) {
        case UP:  // GO UP
          {
            page--;
            if (page < 1) {
              page = 1;
            }
            jFlag = true;
            break;
          }
        case DOWN:  // GO DOWN
          {
            page++;
            if (page > 3) {
              page = 3;
            }
            jFlag = true;
            break;
          }
        case RIGHT:  // RIGHT GOTO start display
          {
            break;
          }
        case LEFT:  // RIGHT GOTO start display
          {
            break;
          }
        case PUSH:  // PUSH  save EEPROM & GOTO start display
          {
            saveEEPROM();
            SetupMenu = false;
            break;
          }
      }
    if (jPos == NOTHING) jFlag = false;
    if (encContrFlag != 0)
      switch (page) {
        case 1:
          {
            coilEncoderIPR = coilEncoderIPR + 10 * encContrFlag;
            encContrFlag = 0;
            break;
          }
        case 2:
          {
            stepperIPR = stepperIPR + 10 * encContrFlag;
            encContrFlag = 0;
            break;
          }
        case 3:
          {
            shaftStep = shaftStep + 1 * encContrFlag;
            encContrFlag = 0;
            break;
          }
      }
    display.clear();
    switch (page) {
      case 1:
        {
          display.drawString(6, 2, "coilEncIPR");
          display.drawString(6, 35, (String)coilEncoderIPR);
          display.display();
          break;
        }
      case 2:
        {
          display.drawString(6, 2, "stepperIPR");
          display.drawString(6, 35, (String)stepperIPR);
          display.display();
          break;
        }
      case 3:
        {
          display.drawString(6, 2, "shaftStep");
          display.drawString(6, 35, (String)shaftStep);
          display.display();
          break;
        }
    }
    delay(100);
  }
  jFlag = false;
  activePunkt = 1;
  page = 1;

  //rotateDir = BACKWARD;
  count = 0;
  voltage = (float)analogRead(VOLTAGEpin) / 4096 * 3.5 * 10;
  display.clear();
  display.drawString(0, 2, String(voltage, 1));
  display.drawString(0, 35, "Go");
  display.display();
  direction = BACKWARD;  // Переміщення каретки в початок
  digitalWrite(DIR, direction);

  Serial.println("GO");
  do {
    makeStep();
  } while (digitalRead(pHome));

  display.clear();
  display.drawString(0, 35, "Home!");
  display.display();
  Serial.println();
  Serial.println("Home!");
  direction = !direction;
  digitalWrite(DIR, direction);
  encCoilCount = 0;
  forStepCount = 0;
  lastMillis = millis();
}

void loop() {

  switch (STAGE) {
    case 1:
      {  // MENU
        jPos = MyanalogRead();
        //Serial.println(jPos);
        if (!jFlag)
          switch (jPos) {
            case UP:  // GO UP
              {
                activePunkt--;
                if (activePunkt < 1) {
                  page--;
                  activePunkt = 2;
                  if (page < 1) {
                    page = 1;
                    activePunkt = 1;
                  }
                };
                jFlag = true;
                break;
              }
            case DOWN:  // GO DOWN
              {
                activePunkt++;
                if (activePunkt > 2) {
                  page++;
                  activePunkt = 1;
                  if (page > 3) {
                    page = 3;
                    activePunkt = 2;
                  }
                }
                jFlag = true;
                break;
              }
            case RIGHT:  // RIGHT GOTO start display
              {
                STAGE = 2;
                calculate();
                jFlag = true;
                break;
              }
            case PUSH:  // PUSH  save EEPROM & GOTO start display
              {
                STAGE = 2;
                saveEEPROM();
                calculate();
                motorPWM = 101;
                jFlag = true;
                AUTO = true;
                break;
              }
          }
        if (jPos == NOTHING) jFlag = false;
        if (encContrFlag != 0)
          switch (activePunkt) {
            case 1:
              {
                switch (page) {
                  case 1:
                    {
                      dFiber = dFiber + 0.01 * encContrFlag;
                      encContrFlag = 0;
                      break;
                    }
                  case 2:
                    {
                      lCoil = lCoil + 1 * encContrFlag;
                      encContrFlag = 0;
                      break;
                    }
                  case 3:
                    {
                      dCoil = dCoil + 1 * encContrFlag;
                      encContrFlag = 0;
                      break;
                    }
                }
                break;
              }
            case 2:
              {
                switch (page) {
                  case 1:
                    {
                      lengthEnd = lengthEnd + 100 * encContrFlag;
                      encContrFlag = 0;
                      break;
                    }
                  case 2:
                    {
                      coilType = coilType + 1 * encContrFlag;
                      if (coilType > 1) coilType = 1;
                      if (coilType < 0) coilType = 0;
                      encContrFlag = 0;
                      break;
                    }
                  case 3:
                    {
                      break;
                    }
                    break;
                }
              }
          }
        display.clear();
        switch (page) {
          case 1:
            {
              display.drawString(0, 2 + 33 * (activePunkt - 1), "-");
              display.drawString(6, 2, "dFib=");
              display.drawString(76, 2, (String)dFiber);
              display.drawString(6, 35, "Km=");  // =count/100/200*1000*60
              lengthEnd_km = (float)lengthEnd / 1000;
              display.drawString(65, 35, String(lengthEnd_km, 1));
              display.display();
              break;
            }
          case 2:
            {
              display.drawString(0, 2 + 33 * (activePunkt - 1), "-");
              display.drawString(6, 2, "lKot=");
              display.drawString(76, 2, (String)lCoil);
              if (coilType == 1) display.drawString(6, 35, "Konusna");
              if (coilType == 0) display.drawString(6, 35, "Pryama");
              // =count/100/200*1000*60
              // lengthEnd_km = (float)lengthEnd / 1000;
              // display.drawString(75, 35, String(lengthEnd_km, 1));
              display.display();
              break;
            }
          case 3:
            {
              display.drawString(0, 2 + 33 * (activePunkt - 1), "-");
              display.drawString(6, 2, "dKot=");
              display.drawString(76, 2, (String)dCoil);
              display.drawString(6, 35, "Start");  // =count/100/200*1000*60
              //display.drawString(65, 35, String(lengthEnd_km, 1));
              display.display();
              break;
            }
        }
        delay(100);
        break;
      }
    case 2:
      {  // START & RUN
        // обчислення кількості обертів на хвилину та інше
        jPos = MyanalogRead();
        //Serial.println(jPos);
        if (jFlag & jPos == NOTHING) jFlag = false;
        if (!jFlag)
          switch (jPos) {
            case UP:
              {  // UP  -  SPEED up
                motorPWM++;
                if (motorPWM > 200) motorPWM = 200;
                jFlag = true;
                speedSet(MOTOR, motorPWM);
                break;
              }
            case DOWN:
              {  // DOWN - SPEED down
                motorPWM--;
                if (motorPWM < 100) motorPWM = 100;
                jFlag = true;
                speedSet(MOTOR, motorPWM);
                break;
              }
            case RIGHT:
              {  // RIGHT - slowly STOP motor
                STAGE = 3;
                jFlag = true;
                break;
              }
            case LEFT:
              {  // LEFT - return to MENU
                if (motorPWM <= 100) {
                  STAGE = 1;
                  jFlag = true;
                }
                break;
              }
          }

        if (millis() > lastMillis + Delay) {
          lastMillis = millis();

          voltage = avrgVolt((float)analogRead(VOLTAGEpin) / 4096 * 3.5 * 10);  // обчислення заряду батареї

          coilSpeed = encCoilCount * 1000 * 60 / coilEncoderIPR / Delay;  // кількість обертів на хвилину
          encCoilCount = 0;

          display.clear();
          display.drawString(0, 2, String(voltage, 1));
          display.drawString(76, 2, (String)motorPWM);
          display.drawString(0, 35, (String)coilSpeed);  // =count/100/200*1000*60
          display.drawString(65, 35, String(length, 0));
          if (AUTO) display.drawString(63, 2, "a");
          display.display();
          //PrintAll();
        }  // обчислення кількості обертів на хвилину

        // керування рухом каретки укладальника
        if (forStepCount >= countsPerStep_i + tail - 1) {  // перевіряємо, чи пора робити крок кареткою (кількість імпульсів на крок + хвостик - 1)
          makeStep();                                      // робимо крок
          calcStep();                                      // Підрахунок всіх змінних для кроку
        }                                                  // керування рухом каретки укладальника
        if (AUTO & ((length + 500) > lengthEnd)) STAGE = 5;
        break;
      }  // case START & RUN
    case 3:
      {  // SLOW Down
        jPos = MyanalogRead();
        //Serial.println(jPos);
        if (jFlag & jPos == NOTHING) jFlag = false;
        if (!jFlag & jPos == LEFT) {  // LEFT - return to RUN
          STAGE = 2;
          jFlag = true;
        }

        if (millis() > lastMillis + Delay) {
          lastMillis = millis();

          voltage = avrgVolt((float)analogRead(VOLTAGEpin) / 4096 * 3.5 * 10);  // обчислення заряду батареї

          coilSpeed = encCoilCount * 1000 * 60 / coilEncoderIPR / Delay;  // кількість обертів на хвилину
          encCoilCount = 0;

          motorPWM--;
          if (motorPWM <= 100) {
            if (motorPWM < 100) motorPWM = 100;
            STAGE = 4;
          }
          speedSet(MOTOR, motorPWM);

          display.clear();
          display.drawString(0, 2, String(voltage, 1));
          display.drawString(76, 2, (String)motorPWM);
          display.drawString(0, 35, (String)coilSpeed);  // =count/100/200*1000*60
          display.drawString(65, 35, String(length, 0));
          if (AUTO) display.drawString(63, 2, "a");
          display.display();
        }
        if (forStepCount >= countsPerStep_i + tail - 1) {  // перевіряємо, чи пора робити крок кареткою (кількість імпульсів на крок + хвостик - 1)
          makeStep();                                      // робимо крок
          calcStep();                                      // Підрахунок всіх змінних для кроку
        }
        break;
      }  // SLOW Down
    case 4:
      {  // END
        jPos = MyanalogRead();
        //Serial.println(jPos);
        if (jFlag & jPos == NOTHING) jFlag = false;
        if (!jFlag & jPos == LEFT) {  // LEFT - return to RUN
          STAGE = 2;
          jFlag = true;
        }
        if (!jFlag & jPos == PUSH) {  // PUSH- reset
          AUTO = false;
          jFlag = true;
          STAGE = 2;
          motorPWM = 101;
        }
        display.clear();
        display.drawString(0, 2, String(voltage, 1));
        display.drawString(76, 2, "Stop");
        display.drawString(0, 35, (String)coilSpeed);  // =count/100/200*1000*60
        display.drawString(65, 35, String(length, 0));
        if (AUTO) display.drawString(63, 2, "a");
        display.display();
        break;
      }
    case 5:
      {  // STOPPING
        if (millis() > lastMillis + Delay) {
          lastMillis = millis();

          voltage = avrgVolt((float)analogRead(VOLTAGEpin) / 4096 * 3.5 * 10);  // обчислення заряду батареї

          coilSpeed = encCoilCount * 1000 * 60 / coilEncoderIPR / Delay;  // кількість обертів на хвилину
          encCoilCount = 0;

          float fiberSpeed = coilSpeed * (dCoil + layer * dFiber * 2) * M_PI / 60 / 1000;
          float lengthToStop = (motorPWM - 105) * 2 * fiberSpeed;
          if (lengthToStop >= lengthEnd - length) {
            motorPWM--;
            if (motorPWM <= 100) {
              if (motorPWM < 100) motorPWM = 100;
              STAGE = 4;
            }
            speedSet(MOTOR, motorPWM);
          }
          display.clear();
          display.drawString(0, 2, String(voltage, 1));
          display.drawString(76, 2, (String)motorPWM);
          display.drawString(0, 35, (String)coilSpeed);  // =count/100/200*1000*60
          display.drawString(65, 35, String(length, 0));
          if (AUTO) display.drawString(63, 2, "a");
          display.display();
        }
        if (forStepCount >= countsPerStep_i + tail - 1) {  // перевіряємо, чи пора робити крок кареткою (кількість імпульсів на крок + хвостик - 1)
          makeStep();                                      // робимо крок
          calcStep();                                      // Підрахунок всіх змінних для кроку
        }
        break;
      }
  }
}
