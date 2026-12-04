#include <ESP32Servo.h> // احذف السطر ده فقط لو مش هتثبت مكتبة السيرفو ومش هتستخدمه

// =========================================================================
// [1] لوحة الأطراف (عدّل القيم دي بس وقت التجميع - سيب غير المستخدم -1)
// =========================================================================

// --- مصفوفة حساسات الـ IR (من الشمال لليمين) ---
const int NUM_IR_SENSORS = 8; // عدّلها لـ 5 أو 8 حسب المصفوفة
const int IR_PINS[NUM_IR_SENSORS] = {
  -1, -1, -1, -1, -1, -1, -1, -1
};

// --- درايفر المواتير ---
const int LEFT_IN1  = -1;
const int LEFT_IN2  = -1;
const int LEFT_ENA  = -1; // سيبها -1 لو الدرايفر MX1508 (بدون ENA)

const int RIGHT_IN3 = -1;
const int RIGHT_IN4 = -1;
const int RIGHT_ENB = -1; // سيبها -1 لو الدرايفر MX1508 (بدون ENB)

// --- حساس الـ Ultrasonic ---
const int TRIG_PIN  = -1;
const int ECHO_PIN  = -1; // تذكر Voltage Divider لو الحساس 5V

// --- المكونات الاختيارية ---
const int SERVO_PIN  = -1; // سيبها -1 لو الـ Ultrasonic ثابت بدون Servo
const int BUZZER_PIN = -1; // سيبها -1 لو مفيش Buzzer

// =========================================================================
// [2] إعدادات نوع الهاردوير واتجاهاته (تعديل سريع بدل فك الأسلاك)
// =========================================================================
const bool IS_QTR_RC          = false; // true لـ Pololu QTR-8RC | false للـ IR الرقمي العادي
const int  LINE_DIGITAL_STATE = HIGH;  // HIGH أو LOW حسب إشارة الحساس على الخط الأسود
const int  QTR_THRESHOLD_US   = 600;   // عتبة التفريغ لـ QTR-RC فقط

const bool INVERT_LEFT_MOTOR  = false; // اعملها true لو الموتور الشمال بيلف لورا
const bool INVERT_RIGHT_MOTOR = false; // اعملها true لو الموتور اليمين بيلف لورا
const bool INVERT_IR_ORDER    = false; // اعملها true لو المصفوفة متركبة مقلوبة (يمين/شمال)
const bool ACTIVE_BUZZER      = true;  // true لـ Active Buzzer | false لـ Passive

// =========================================================================
// [3] متغيرات المعايرة والـ PID وتفادي العوائق
// =========================================================================
// معاملات الـ PID
float Kp = 25.0;
float Ki = 0.0;
float Kd = 15.0;

// السرعات (0 إلى 255)
int BASE_SPEED   = 150;
int TURN_SPEED   = 135;
int SEARCH_SPEED = 115;

// إعدادات تفادي العوائق
float OBSTACLE_DIST_CM   = 18.0;  // المسافة اللي عندها تبدأ التفادي (سم)
bool  SCAN_BEFORE_AVOID  = true;  // true: افحص يمين وشمال | false: اتفادى في الاتجاه الافتراضي
bool  DEFAULT_AVOID_LEFT = false; // الاتجاه الافتراضي لو الفحص مقفول

// زوايا السيرفو (لو مستخدم)
int SERVO_CENTER_ANGLE = 90;
int SERVO_RIGHT_ANGLE  = 25;
int SERVO_LEFT_ANGLE   = 155;

// أزمنة المناورة (بالملي ثانية - تُعاير على الأرضية الفعلية)
int SCAN_PIVOT_MS    = 220;  // زمن التفاف العربية للمسح لو مفيش Servo
int TURN_90_MS       = 380;  // زمن دوران 90 درجة
int CLEAR_WIDTH_MS   = 550;  // زمن الابتعاد عن عرض العائق
int CLEAR_LENGTH_MS  = 850;  // زمن تجاوز طول العائق
int SEARCH_TIMEOUT_MS = 3500; // أقصى زمن بحث عن الخط بعد التفادي

// =========================================================================
// [4] المتغيرات الداخلية (لا تحتاج لتعديل)
// =========================================================================
Servo scannerServo;
bool sensorStates[16]; // يدعم حتى 16 حساس IR
float lastError = 0.0;
float integral = 0.0;
unsigned long lastUltrasonicCheck = 0;

// تعريف استخدام درايفر بـ ENA/ENB أم لا
bool hasEnablePins() {
  return (LEFT_ENA >= 0 && RIGHT_ENB >= 0);
}

// =========================================================================
// [5] التهيئة (Setup)
// =========================================================================
void setup() {
  Serial.begin(115200);

  // تهيئة الـ IR
  if (!IS_QTR_RC) {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      if (IR_PINS[i] >= 0) pinMode(IR_PINS[i], INPUT);
    }
  }

  // تهيئة الـ Ultrasonic
  if (TRIG_PIN >= 0) pinMode(TRIG_PIN, OUTPUT);
  if (ECHO_PIN >= 0) pinMode(ECHO_PIN, INPUT);

  // تهيئة الـ Buzzer
  if (BUZZER_PIN >= 0) {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
  }

  // تهيئة الـ Servo (حجز تايمر 0 أولاً لمنع التعارض مع PWM المواتير)
  if (SERVO_PIN >= 0) {
    ESP32PWM::allocateTimer(0);
    scannerServo.setPeriodHertz(50);
    scannerServo.attach(SERVO_PIN, 500, 2400);
    scannerServo.write(SERVO_CENTER_ANGLE);
  }

  // تهيئة المواتير (اختيار قنوات PWM بعيدة عن تايمر 0)
  initMotors();
  setMotors(0, 0);

  beep(120);
  delay(800);
}

// =========================================================================
// [6] الحلقة الرئيسية (Loop)
// =========================================================================
void loop() {
  // فحص العوائق كل 60 مللي ثانية (فقط لو الـ Ultrasonic متوصل)
  if (TRIG_PIN >= 0 && ECHO_PIN >= 0 && (millis() - lastUltrasonicCheck >= 60)) {
    lastUltrasonicCheck = millis();
    float dist = getDistanceCM();

    if (dist > 0 && dist <= OBSTACLE_DIST_CM) {
      avoidObstacle();
      return;
    }
  }

  followLinePID();
}

// =========================================================================
// [7] دوال تفادي العوائق (تتكيف مع وجود Servo أو بدونه)
// =========================================================================
void avoidObstacle() {
  setMotors(0, 0);
  beep(120); delay(70); beep(120);

  bool goLeft = DEFAULT_AVOID_LEFT;

  if (SCAN_BEFORE_AVOID) {
    float rightDist = 300.0;
    float leftDist  = 300.0;

    if (SERVO_PIN >= 0) {
      // المسح باستخدام الـ Servo
      scannerServo.write(SERVO_RIGHT_ANGLE);
      delay(350);
      rightDist = getDistanceCM();

      scannerServo.write(SERVO_LEFT_ANGLE);
      delay(400);
      leftDist = getDistanceCM();

      scannerServo.write(SERVO_CENTER_ANGLE);
      delay(250);
    } else {
      // المسح بالتفاف جسم العربية (بدون Servo)
      turnRight(SCAN_PIVOT_MS);
      rightDist = getDistanceCM();

      turnLeft(SCAN_PIVOT_MS * 2);
      leftDist = getDistanceCM();

      turnRight(SCAN_PIVOT_MS);
    }

    // لو الاتجاهين ضيقين، ارجع للخلف قليلاً
    if (rightDist < 15.0 && leftDist < 15.0) {
      setMotors(-TURN_SPEED, -TURN_SPEED);
      delay(300);
      setMotors(0, 0);
      delay(100);
    }

    goLeft = (leftDist >= rightDist);
  }

  // تنفيذ المناورة حول العائق
  if (goLeft) {
    turnLeft(TURN_90_MS);
    moveForward(CLEAR_WIDTH_MS);
    turnRight(TURN_90_MS);
    moveForward(CLEAR_LENGTH_MS);
    turnRight((int)(TURN_90_MS * 0.65));
  } else {
    turnRight(TURN_90_MS);
    moveForward(CLEAR_WIDTH_MS);
    turnLeft(TURN_90_MS);
    moveForward(CLEAR_LENGTH_MS);
    turnLeft((int)(TURN_90_MS * 0.65));
  }

  // البحث عن الخط الأسود والعودة إليه
  setMotors(SEARCH_SPEED, SEARCH_SPEED);
  unsigned long searchStart = millis();
  while (!isLineDetected()) {
    if (millis() - searchStart > (unsigned long)SEARCH_TIMEOUT_MS) {
      setMotors(0, 0);
      beep(600);
      while (1); // إيقاف أمان
    }
    delay(5);
  }

  // تعديل اتجاه العربية على الخط وتصفير أخطاء الـ PID
  setMotors(0, 0);
  beep(80);
  delay(80);

  if (goLeft) {
    turnLeft((int)(TURN_90_MS * 0.45));
  } else {
    turnRight((int)(TURN_90_MS * 0.45));
  }

  lastError = 0.0;
  integral = 0.0;
}

// =========================================================================
// [8] دوال قراءة الـ IR والـ PID الديناميكي
// =========================================================================
void readIRSensors() {
  if (IS_QTR_RC) {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      if (IR_PINS[i] < 0) continue;
      pinMode(IR_PINS[i], OUTPUT);
      digitalWrite(IR_PINS[i], HIGH);
    }
    delayMicroseconds(10);

    unsigned long startTime = micros();
    unsigned long decayTime[16];
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      if (IR_PINS[i] >= 0) pinMode(IR_PINS[i], INPUT);
      decayTime[i] = 2500;
    }

    while (micros() - startTime < 2500) {
      unsigned long elapsed = micros() - startTime;
      for (int i = 0; i < NUM_IR_SENSORS; i++) {
        if (IR_PINS[i] >= 0 && digitalRead(IR_PINS[i]) == LOW && elapsed < decayTime[i]) {
          decayTime[i] = elapsed;
        }
      }
    }

    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      int idx = INVERT_IR_ORDER ? (NUM_IR_SENSORS - 1 - i) : i;
      sensorStates[idx] = (IR_PINS[i] >= 0) && (decayTime[i] >= (unsigned long)QTR_THRESHOLD_US);
    }
  } else {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      int idx = INVERT_IR_ORDER ? (NUM_IR_SENSORS - 1 - i) : i;
      sensorStates[idx] = (IR_PINS[i] >= 0) && (digitalRead(IR_PINS[i]) == LINE_DIGITAL_STATE);
    }
  }
}

bool isLineDetected() {
  readIRSensors();
  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    if (sensorStates[i]) return true;
  }
  return false;
}

void followLinePID() {
  readIRSensors();

  float sum = 0.0;
  int activeSensors = 0;
  float centerOffset = (NUM_IR_SENSORS - 1) / 2.0;

  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    if (sensorStates[i]) {
      float weight = i - centerOffset; // أوزان متماثلة تلقائياً لأي عدد حساسات
      sum += weight;
      activeSensors++;
    }
  }

  if (activeSensors == 0) {
    float correction = Kp * lastError;
    setMotors((int)(BASE_SPEED + correction), (int)(BASE_SPEED - correction));
    return;
  }

  float error = sum / activeSensors;
  integral = constrain(integral + error, -50.0, 50.0);
  float derivative = error - lastError;
  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  int leftSpeed  = constrain((int)(BASE_SPEED + correction), -255, 255);
  int rightSpeed = constrain((int)(BASE_SPEED - correction), -255, 255);
  setMotors(leftSpeed, rightSpeed);
}

// =========================================================================
// [9] دوال الهاردوير (Ultrasonic + Motor Driver + Buzzer)
// =========================================================================
float getDistanceCM() {
  if (TRIG_PIN < 0 || ECHO_PIN < 0) return 999.0;

  float readings[3];
  for (int i = 0; i < 3; i++) {
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    long duration = pulseIn(ECHO_PIN, HIGH, 20000);
    readings[i] = (duration == 0) ? 300.0 : (duration * 0.0343) / 2.0;
    delay(8);
  }

  // Median Filter لرفض القراءات العشوائية
  if (readings[0] > readings[1]) { float t = readings[0]; readings[0] = readings[1]; readings[1] = t; }
  if (readings[1] > readings[2]) { float t = readings[1]; readings[1] = readings[2]; readings[2] = t; }
  if (readings[0] > readings[1]) { float t = readings[0]; readings[0] = readings[1]; readings[1] = t; }
  return readings[1];
}

void attachPWM(int pin, int channel) {
  if (pin < 0) return;
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(pin, 5000, 8);
  #else
    ledcSetup(channel, 5000, 8);
    ledcAttachPin(pin, channel);
  #endif
}

void writePWM(int pin, int channel, int value) {
  if (pin < 0) return;
  int v = constrain(value, 0, 255);
  #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pin, v);
  #else
    ledcWrite(channel, v);
  #endif
}

void initMotors() {
  if (hasEnablePins()) {
    // وضع L298N / TB6612FNG
    if (LEFT_IN1 >= 0)  pinMode(LEFT_IN1, OUTPUT);
    if (LEFT_IN2 >= 0)  pinMode(LEFT_IN2, OUTPUT);
    if (RIGHT_IN3 >= 0) pinMode(RIGHT_IN3, OUTPUT);
    if (RIGHT_IN4 >= 0) pinMode(RIGHT_IN4, OUTPUT);
    attachPWM(LEFT_ENA, 4);
    attachPWM(RIGHT_ENB, 5);
  } else {
    // وضع MX1508 (PWM مباشر على IN1..IN4)
    attachPWM(LEFT_IN1, 4);
    attachPWM(LEFT_IN2, 5);
    attachPWM(RIGHT_IN3, 6);
    attachPWM(RIGHT_IN4, 7);
  }
}

void setSingleMotor(int inA, int inB, int enPin, int chA, int chB, int chEn, int speed, bool invert) {
  if (invert) speed = -speed;
  int pwm = constrain(abs(speed), 0, 255);

  if (enPin >= 0) {
    // وضع ENA/ENB
    if (inA >= 0 && inB >= 0) {
      if (speed > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
      else if (speed < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
      else                { digitalWrite(inA, LOW);  digitalWrite(inB, LOW); }
    }
    writePWM(enPin, chEn, pwm);
  } else {
    // وضع PWM مباشر على الأطراف
    if (speed >= 0) {
      writePWM(inA, chA, pwm);
      writePWM(inB, chB, 0);
    } else {
      writePWM(inA, chA, 0);
      writePWM(inB, chB, pwm);
    }
  }
}

void setMotors(int leftSpeed, int rightSpeed) {
  setSingleMotor(LEFT_IN1, LEFT_IN2, LEFT_ENA, 4, 5, 4, leftSpeed, INVERT_LEFT_MOTOR);
  setSingleMotor(RIGHT_IN3, RIGHT_IN4, RIGHT_ENB, 6, 7, 5, rightSpeed, INVERT_RIGHT_MOTOR);
}

void beep(int durationMs) {
  if (BUZZER_PIN < 0) return;
  if (ACTIVE_BUZZER) {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(durationMs);
    digitalWrite(BUZZER_PIN, LOW);
  } else {
    tone(BUZZER_PIN, 2000, durationMs);
    delay(durationMs);
  }
}

void turnLeft(int durationMs) {
  setMotors(-TURN_SPEED, TURN_SPEED);
  delay(durationMs);
  setMotors(0, 0);
  delay(100);
}

void turnRight(int durationMs) {
  setMotors(TURN_SPEED, -TURN_SPEED);
  delay(durationMs);
  setMotors(0, 0);
  delay(100);
}

void moveForward(int durationMs) {
  setMotors(BASE_SPEED, BASE_SPEED);
  delay(durationMs);
  setMotors(0, 0);
  delay(100);
}