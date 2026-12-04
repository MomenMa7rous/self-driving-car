// =========================================================================
// [1] خيارات المكونات الإضافية (عدّلها فقط لو ركّبت Servo أو Buzzer لاحقاً)
// =========================================================================
#define USE_SERVO false    // غيّرها لـ true لو ركبت Servo (تحتاج مكتبة ESP32Servo)

#if USE_SERVO
  #include <ESP32Servo.h>
  Servo scannerServo;
#endif

// =========================================================================
// [2] توزيعة الأطراف (مطابقة تماماً لقائمتك)
// =========================================================================
// مصفوفة حساسات الـ IR (من D1 إلى D8 - تغذية 3.3V)
const int NUM_IR_SENSORS = 8;
const int IR_PINS[NUM_IR_SENSORS] = {
  32, // D1 -> P32
  23, // D2 -> P23
  22, // D3 -> P22
  21, // D4 -> P21
  19, // D5 -> P19
  18, // D6 -> P18
  16, // D7 -> P16
  17  // D8 -> P17
};

// درايفر المواتير (PWM مباشر على IN1..IN4)
const int LEFT_IN1  = 33; // P33
const int LEFT_IN2  = 25; // P25
const int RIGHT_IN3 = 26; // P26
const int RIGHT_IN4 = 27; // P27

// حساس الـ Ultrasonic (VCC 5V - ضع Voltage Divider على ECHO لحماية P34)
const int TRIG_PIN  = 14; // P14
const int ECHO_PIN  = 34; // P34 (Input-Only)

// أطراف اختيارية (-1 يعني غير موصّل)
const int SERVO_PIN  = -1;
const int BUZZER_PIN = -1;

// =========================================================================
// [3] إعدادات الحساسات وعكس الاتجاهات (بدل فك الأسلاك)
// =========================================================================
const bool IS_QTR_RC          = false; // false لمصفوفة Digital IR (D1..D8) | true لـ Pololu QTR-8RC
const int  LINE_DIGITAL_STATE = HIGH;  // غيّرها لـ LOW لو الحساس بيطلع 0 على الخط الأسود
const int  QTR_THRESHOLD_US   = 600;   // تُستخدم فقط لو IS_QTR_RC = true

const bool INVERT_LEFT_MOTOR  = false; // true لو الموتور الشمال بيلف عكس الاتجاه
const bool INVERT_RIGHT_MOTOR = false; // true لو الموتور اليمين بيلف عكس الاتجاه
const bool INVERT_IR_ORDER    = false; // true لو المصفوفة متركبة مقلوبة (يمين بدل شمال)

// =========================================================================
// [4] متغيرات الـ PID والسرعات وتفادي العوائق
// =========================================================================
float Kp = 24.0;
float Ki = 0.0;
float Kd = 14.0;

int BASE_SPEED   = 150; // السرعة الأساسية على الخط (0 - 255)
int TURN_SPEED   = 135; // سرعة الدوران أثناء التفادي
int SEARCH_SPEED = 115; // سرعة البحث عن الخط بعد تجاوز العائق

float OBSTACLE_DIST_CM   = 18.0; // مسافة اكتشاف العائق (سم)
bool  SCAN_BEFORE_AVOID  = true; // true: يفحص يمين وشمال | false: يتفادى في الاتجاه الافتراضي
bool  DEFAULT_AVOID_LEFT = false;

// زوايا السيرفو (لو USE_SERVO = true)
int SERVO_CENTER_ANGLE = 90;
int SERVO_RIGHT_ANGLE  = 25;
int SERVO_LEFT_ANGLE   = 155;

// أزمنة المناورة بالملي ثانية (تُعاير عملياً على التراك)
int SCAN_PIVOT_MS     = 220;  // زمن التفاف العربية للمسح بدون Servo
int TURN_90_MS        = 380;  // زمن دوران 90 درجة
int CLEAR_WIDTH_MS    = 550;  // زمن الابتعاد عن عرض العائق
int CLEAR_LENGTH_MS   = 850;  // زمن تجاوز طول العائق
int SEARCH_TIMEOUT_MS = 3500; // أقصى زمن للبحث عن الخط

// =========================================================================
// [5] المتغيرات الداخلية
// =========================================================================
bool sensorStates[NUM_IR_SENSORS];
float lastError = 0.0;
float integral = 0.0;
unsigned long lastUltrasonicCheck = 0;

// =========================================================================
// [6] التهيئة (Setup)
// =========================================================================
void setup() {
  Serial.begin(115200);

  if (!IS_QTR_RC) {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      pinMode(IR_PINS[i], INPUT);
    }
  }

  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  if (BUZZER_PIN >= 0) {
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
  }

  #if USE_SERVO
    if (SERVO_PIN >= 0) {
      ESP32PWM::allocateTimer(0);
      scannerServo.setPeriodHertz(50);
      scannerServo.attach(SERVO_PIN, 500, 2400);
      scannerServo.write(SERVO_CENTER_ANGLE);
    }
  #endif

  // تهيئة PWM للمواتير (5 kHz, 8-bit) على قنوات بعيدة عن Timer 0
  attachPWM(LEFT_IN1, 4);
  attachPWM(LEFT_IN2, 5);
  attachPWM(RIGHT_IN3, 6);
  attachPWM(RIGHT_IN4, 7);

  setMotors(0, 0);
  beep(100);
  delay(800);
}

// =========================================================================
// [7] الحلقة الرئيسية (Loop)
// =========================================================================
void loop() {
  // فحص سريع للـ Ultrasonic كل 60 مللي ثانية حتى لا نبطئ حلقة الـ PID
  if (millis() - lastUltrasonicCheck >= 60) {
    lastUltrasonicCheck = millis();
    float dist = getDistanceSingleCM(6000); // Timeout 6ms (~100cm) لعدم تعطيل الـ PID

    if (dist > 0 && dist <= OBSTACLE_DIST_CM) {
      // قراءة تأكيدية سريعة لرفض القراءات الشاذة (Spikes)
      delay(10);
      if (getDistanceSingleCM(6000) <= OBSTACLE_DIST_CM) {
        avoidObstacle();
        return;
      }
    }
  }

  followLinePID();
}

// =========================================================================
// [8] خوارزمية تفادي العوائق والعودة للخط
// =========================================================================
void avoidObstacle() {
  setMotors(0, 0);
  beep(120); delay(70); beep(120);

  bool goLeft = DEFAULT_AVOID_LEFT;

  if (SCAN_BEFORE_AVOID) {
    float rightDist = 300.0;
    float leftDist  = 300.0;

    #if USE_SERVO
      if (SERVO_PIN >= 0) {
        scannerServo.write(SERVO_RIGHT_ANGLE);
        delay(350);
        rightDist = getDistanceMedianCM();

        scannerServo.write(SERVO_LEFT_ANGLE);
        delay(400);
        leftDist = getDistanceMedianCM();

        scannerServo.write(SERVO_CENTER_ANGLE);
        delay(250);
      } else {
        scanByCarBody(rightDist, leftDist);
      }
    #else
      scanByCarBody(rightDist, leftDist);
    #endif

    // لو الجانبين مسدودين، ارجع للخلف قليلاً
    if (rightDist < 15.0 && leftDist < 15.0) {
      setMotors(-TURN_SPEED, -TURN_SPEED);
      delay(300);
      setMotors(0, 0);
      delay(100);
    }

    goLeft = (leftDist >= rightDist);
  }

  // مناورة الالتفاف حول العائق
  if (goLeft) {
    turnLeft(TURN_90_MS);
    moveForward(CLEAR_WIDTH_MS);
    turnRight(TURN_90_MS);
    moveForward(CLEAR_LENGTH_MS);
    turnRight((int)(TURN_90_MS * 0.65)); // كسرة ~60° ناحية الخط الأسود
  } else {
    turnRight(TURN_90_MS);
    moveForward(CLEAR_WIDTH_MS);
    turnLeft(TURN_90_MS);
    moveForward(CLEAR_LENGTH_MS);
    turnLeft((int)(TURN_90_MS * 0.65));
  }

  // التحرك ببطء حتى يلتقط أي حساس من الثمانية الخط الأسود
  setMotors(SEARCH_SPEED, SEARCH_SPEED);
  unsigned long searchStart = millis();
  while (!isLineDetected()) {
    if (millis() - searchStart > (unsigned long)SEARCH_TIMEOUT_MS) {
      setMotors(0, 0);
      beep(500);
      while (1); // إيقاف أمان عند عدم العثور على الخط
    }
    delay(5);
  }

  // تعديل اتجاه العربية وتصفير أخطاء الـ PID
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

void scanByCarBody(float &rightDist, float &leftDist) {
  turnRight(SCAN_PIVOT_MS);
  rightDist = getDistanceMedianCM();

  turnLeft(SCAN_PIVOT_MS * 2);
  leftDist = getDistanceMedianCM();

  turnRight(SCAN_PIVOT_MS);
}

// =========================================================================
// [9] قراءة مصفوفة الـ 8 حساسات والـ PID
// =========================================================================
void readIRSensors() {
  if (IS_QTR_RC) {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      pinMode(IR_PINS[i], OUTPUT);
      digitalWrite(IR_PINS[i], HIGH);
    }
    delayMicroseconds(10);

    unsigned long startTime = micros();
    unsigned long decayTime[NUM_IR_SENSORS];
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      pinMode(IR_PINS[i], INPUT);
      decayTime[i] = 2500;
    }

    while (micros() - startTime < 2500) {
      unsigned long elapsed = micros() - startTime;
      for (int i = 0; i < NUM_IR_SENSORS; i++) {
        if (digitalRead(IR_PINS[i]) == LOW && elapsed < decayTime[i]) {
          decayTime[i] = elapsed;
        }
      }
    }

    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      int idx = INVERT_IR_ORDER ? (NUM_IR_SENSORS - 1 - i) : i;
      sensorStates[idx] = (decayTime[i] >= (unsigned long)QTR_THRESHOLD_US);
    }
  } else {
    for (int i = 0; i < NUM_IR_SENSORS; i++) {
      int idx = INVERT_IR_ORDER ? (NUM_IR_SENSORS - 1 - i) : i;
      sensorStates[idx] = (digitalRead(IR_PINS[i]) == LINE_DIGITAL_STATE);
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

  // أوزان متماثلة: -3.5, -2.5, -1.5, -0.5, 0.5, 1.5, 2.5, 3.5
  float sum = 0.0;
  int activeSensors = 0;
  const float centerOffset = (NUM_IR_SENSORS - 1) / 2.0;

  for (int i = 0; i < NUM_IR_SENSORS; i++) {
    if (sensorStates[i]) {
      sum += (i - centerOffset);
      activeSensors++;
    }
  }

  if (activeSensors == 0) {
    // استمرار التصحيح بآخر اتجاه معروف لو الخط خرج لحظياً
    float correction = Kp * lastError;
    setMotors((int)(BASE_SPEED + correction), (int)(BASE_SPEED - correction));
    return;
  }

  float error = sum / activeSensors;
  integral = constrain(integral + error, -50.0, 50.0); // منع Integral Windup
  float derivative = error - lastError;
  float correction = (Kp * error) + (Ki * integral) + (Kd * derivative);
  lastError = error;

  int leftSpeed  = constrain((int)(BASE_SPEED + correction), -255, 255);
  int rightSpeed = constrain((int)(BASE_SPEED - correction), -255, 255);
  setMotors(leftSpeed, rightSpeed);
}

// =========================================================================
// [10] دوال الـ Ultrasonic والمواتير (LEDC) والـ Buzzer
// =========================================================================
float getDistanceSingleCM(unsigned long timeoutUs) {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  long duration = pulseIn(ECHO_PIN, HIGH, timeoutUs);
  if (duration == 0) return 300.0;
  return (duration * 0.0343) / 2.0;
}

float getDistanceMedianCM() {
  float r[3];
  for (int i = 0; i < 3; i++) {
    r[i] = getDistanceSingleCM(20000);
    delay(8);
  }
  if (r[0] > r[1]) { float t = r[0]; r[0] = r[1]; r[1] = t; }
  if (r[1] > r[2]) { float t = r[1]; r[1] = r[2]; r[2] = t; }
  if (r[0] > r[1]) { float t = r[0]; r[0] = r[1]; r[1] = t; }
  return r[1];
}

void attachPWM(int pin, int channel) {
  #if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcAttach(pin, 5000, 8);
  #else
    ledcSetup(channel, 5000, 8);
    ledcAttachPin(pin, channel);
  #endif
}

void writePWM(int pin, int channel, int value) {
  int v = constrain(value, 0, 255);
  #if defined(ESP_ARDUINO_VERSION) && ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    ledcWrite(pin, v);
  #else
    ledcWrite(channel, v);
  #endif
}

void setMotors(int leftSpeed, int rightSpeed) {
  if (INVERT_LEFT_MOTOR)  leftSpeed  = -leftSpeed;
  if (INVERT_RIGHT_MOTOR) rightSpeed = -rightSpeed;

  // الموتور الشمال (IN1 = P33, IN2 = P25)
  if (leftSpeed >= 0) {
    writePWM(LEFT_IN1, 4, leftSpeed);
    writePWM(LEFT_IN2, 5, 0);
  } else {
    writePWM(LEFT_IN1, 4, 0);
    writePWM(LEFT_IN2, 5, -leftSpeed);
  }

  // الموتور اليمين (IN3 = P26, IN4 = P27)
  if (rightSpeed >= 0) {
    writePWM(RIGHT_IN3, 6, rightSpeed);
    writePWM(RIGHT_IN4, 7, 0);
  } else {
    writePWM(RIGHT_IN3, 6, 0);
    writePWM(RIGHT_IN4, 7, -rightSpeed);
  }
}

void beep(int durationMs) {
  if (BUZZER_PIN < 0) return;
  digitalWrite(BUZZER_PIN, HIGH);
  delay(durationMs);
  digitalWrite(BUZZER_PIN, LOW);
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