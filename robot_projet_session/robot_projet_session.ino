#include <MeAuriga.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>

enum State {
  ATTENTE,
  CALIBRATION,
  DEMARRAGE,
  RECHERCHE_DE_LIGNE,
  SUIVI_DE_LIGNE,
  VIRAGE,
  APPROCHE_DU_COLIS,
  DEMI_TOUR,
  ATTENTIF,
  VERIFICATION,
  STATIONNEMENT,
  MANUEL,
  TERMINE,
  SEARCH_LINE_BACKWARD,
  PARK,
  GO_PARKING
};

State currentState = ATTENTE;
State requestedState = ATTENTE;

enum ManState {
  FORWARD,
  BACKWARD,
  RIGHT,
  LEFT,
  STOP
};

ManState curManState = STOP;
ManState requestedManState = STOP;

unsigned long currentTime = 0;
unsigned long chrono = 0;
unsigned long startTime = 0;
bool missionStarted = false;
bool missionInProgress = false;
bool hasPackage = false;
int checkpoint = 0;

const int PULSE = 9;
const double RATIO = 39.267;

const double DIAMETER = 6.5;
const int TICK_TOUR = PULSE * RATIO;
const double CIRC_WHEEL = PI * DIAMETER;

const int TURN_90 = 90;
const int TURN_180 = 180;
int speed = 60;
const int MIN_PWM = 35;
const int MAX_PWM = 255;

#define LEDNUM 12
#define LEDPIN 44

MeRGBLed led(PORT0, LEDNUM);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);
MeUltrasonicSensor distSensor(PORT_6);
MeGyro gyro(0, 0x69);

double zAngle = 0.0;
double distance = 0;

#define NB_IR 5
bool isCalibrated = false;
Adafruit_seesaw ss;
struct Sensor{
  int minVal = 1023;
  int maxVal = 0;
  int value;
  int normalizedValue;
};
Sensor sensors[NB_IR];

const int MAX_PARAMS = 10;
	
#define BUZZER_PIN 45
bool buzzerToggle = false;

void rightEncoderInterrupt(void) {
  if (digitalRead(encoderRight.getPortB()) == 0) {
    encoderRight.pulsePosMinus();
  } else {
    encoderRight.pulsePosPlus();
  }
}

void leftEncoderInterrupt(void) {
  if (digitalRead(encoderLeft.getPortB()) == 0) {
    encoderLeft.pulsePosMinus();
  } else {
    encoderLeft.pulsePosPlus();
  }
}


void encoderSetup() {
  attachInterrupt(encoderRight.getIntNum(), rightEncoderInterrupt, RISING);
  attachInterrupt(encoderLeft.getIntNum(), leftEncoderInterrupt, RISING);

  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);

  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);

  encoderRight.setPulse(PULSE);
  encoderLeft.setPulse(PULSE);

  encoderRight.setRatio(RATIO);
  encoderLeft.setRatio(RATIO);

  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);

  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);
}

void shutAllLeds() {
  led.setColor(0, 0, 0);
  led.show();
}

void serialEvent() { 
  static String receivedData = "";

  if (!Serial.available()) return;

  receivedData = Serial.readStringUntil('\n');
  parseData(receivedData);
}

void setup() {
  Serial.begin(115200);

  led.setpin(LEDPIN);
  encoderSetup();
  gyro.begin();
  shutAllLeds();

  if (!ss.begin()) {
    Serial.println("Erreur de connexion au LyneTracker");
    while (1);
  }
  Serial.println("Connexion réussie au LyneTracker!");
}


void loop() {
  currentTime = millis();
  distance = getDistance(currentTime);
  gyroTask(currentTime);
  sensorsTask(currentTime);
  stateManager(currentTime);
  encodersTask();
  sendPeriodicTelemetry(currentTime);
  chronoTask(currentTime);
}

void turnOnLedAt(int i){
  led.setColor(i, 50, 0, 50);
  led.show();
}

void chronoTask(unsigned long ct){
  if (missionStarted){
    startTime = ct;
    missionStarted = false;
    return;
  }

  if (missionInProgress){
    chrono = ct - startTime;
  }
}

void sendPeriodicTelemetry(unsigned long ct) {
  static unsigned long lastTime = 0;
  const int rate = 1000;

  if (ct - lastTime < rate) {
    return;
  }

  lastTime = ct;

  StaticJsonDocument<256> doc;

  doc["ts"] = ct;
  doc["chrono"] = chrono;
  doc["gz"] = zAngle;

  
  JsonObject pwm = doc.createNestedObject("pwm");
  pwm["l"] = encoderLeft.getCurPwm();
  pwm["r"] = encoderRight.getCurPwm();

  JsonArray sensorsArr = doc.createNestedArray("capt");
  for (int i = 0; i < 5; i++) {
    sensorsArr.add(sensors[i].normalizedValue);
  }

  serializeJson(doc, Serial);
  Serial.println();
}

void sendStateTelemetry(unsigned long ct){
  StaticJsonDocument<256> doc;

  doc["ts"] = ct;
  doc["chrono"] = chrono;
  doc["etat"] = currentState;

  serializeJson(doc, Serial);
  Serial.println();
}

void sendCheckpointTelemetry(unsigned long ct){
  StaticJsonDocument<256> doc;

  doc["ts"] = ct;
  doc["chrono"] = chrono;
  doc["cp"] = checkpoint;

  serializeJson(doc, Serial);
  Serial.println();
}

void parseData(String& receivedData){
 if (receivedData.startsWith("!!")){
    receivedData.remove(0, 2);
    handleCommand(receivedData);
  }
  else{
    handleCommand(receivedData);
  }
}

void handleCommand(const String& cmd) {
  bool invalidCommand = false;

  int index = cmd.indexOf(',');
  if (index == -1) {
    if (cmd == "E"){
      klaxon();
    }
    else if (cmd == "C"){
      Serial.println("j'ai exécuté C");
      requestedState = CALIBRATION;
    }
    else if (cmd == "GO"){
      Serial.println("j'ai exécuté GO");
      requestedState = DEMARRAGE;
    }
    else if (cmd == "STOP"){
      missionInProgress = false;
      Serial.println("j'ai exécuté STOP");
      requestedState = ATTENTE;
    }
    else if (cmd == "MAN"){
      Serial.println("j'ai exécuté MAN");
      requestedState = MANUEL;
    }else if (cmd == "P"){
      requestedState = GO_PARKING;
    }
    else if (currentState == MANUEL){
      if (cmd == "W"){
        requestedManState = FORWARD;
      }
      else if (cmd == "A"){
        requestedManState = LEFT;
      }
      else if (cmd == "S"){
        requestedManState = BACKWARD;
      }
      else if (cmd == "D"){
        requestedManState = RIGHT;
      }else if (cmd == "T"){
        requestedManState = STOP;
      }else{
        invalidCommand = true;
      }
    }
    else{
      invalidCommand = true;
    }
  }
  else {
    String leftPart = cmd.substring(0, index);

    if (leftPart == "p"){
      String rightPart = cmd.substring(index + 1);
      int value = rightPart.toInt();
      setSpeed(value);
    }
    else if (leftPart == "l"){
      String params[MAX_PARAMS];
      int begin = 2;
      int comma = 0;
      
      int countParams = 0;
    
      while (comma != -1) {
          comma = cmd.indexOf(',', begin);
          params[countParams] = cmd.substring(begin, comma);
          begin = comma;
          begin++;
          countParams++;
      }

      if (countParams == 3){
        int r = params[0].toInt();
        int g = params[1].toInt();
        int b = params[2].toInt();
        led.setColor(r, g, b);
      }else if (countParams == 4){
        int i = params[0].toInt();
        int r = params[1].toInt();
        int g = params[2].toInt();
        int b = params[3].toInt();
        led.setColor(i, r, g, b);
      }
      led.show();

      Serial.print("j'ai exécuté ");
      Serial.println(cmd);
    }
    else {
      invalidCommand = true;
    }
  }

  if (invalidCommand){
    Serial.println("Commande invalide");
  }
}

void klaxon(){
  buzzerToggle = !buzzerToggle;

  if (buzzerToggle){
    analogWrite(BUZZER_PIN, 127);
  }
  else{
    analogWrite(BUZZER_PIN, 0);
  }
}

void setSpeed(int value){
  Serial.print("j'ai exécuté p,");
  Serial.println(value);

  if (value < 50){
    value = 50;
  }
  else if (value > 255){
    value = 255;
  }

  speed = value;
}

void goStraight(int direction, bool firstRun = false){
  static double zAngleGoal = 0.0;

  static double previousError = 0.0;

  const double kp = 4.0;
  const double kd = 1.0;

  if (firstRun) {
    firstRun = false;

    zAngleGoal = zAngle;

    return;
  }

  double error = zAngle - zAngleGoal;

  double output = kp * error + kd * (error - previousError);

  previousError = error;

  encoderLeft.setTarPWM((speed * direction) - output);
  encoderRight.setTarPWM((speed * -(direction)) - output);
}


void encodersTask() {
  encoderRight.loop();
  encoderLeft.loop();
}

double getDistance(unsigned long ct){
  static unsigned long lastTime = 0;
  int rate = 100;
  static double lastDistance = 400;

  if (ct - lastTime < rate){
    return lastDistance;
  }

  lastTime = ct;

  lastDistance = distSensor.distanceCm();

  return lastDistance;
}

void sensorsTask(unsigned long ct){
  static unsigned long lt = 0;
  int rate = 10;

  if (ct - lt < rate) return;

  lt = ct;

  for (int i = 0; i < NB_IR; i++){
    sensors[i].value = ss.analogRead(i);
  }
}

void gyroTask(unsigned long ct){
  static double previousZ = 0.0;
  static bool firstTime = true;

  gyro.update();
  double z = gyro.getAngleZ();

  if (firstTime) {
    firstTime = false;
    previousZ = z;
    return;
  }

  double delta = z - previousZ;

  if (delta > 180) delta -= 360;
  else if (delta < -180) delta += 360;

  zAngle += delta;
  previousZ = z;
}

int limitSpeed(float value, int maxSpeed) {
  value = constrain(value, -maxSpeed, maxSpeed);

  if (fabs(value) < MIN_PWM) {
    value = value < 0 ? -MIN_PWM : MIN_PWM;
  }

  return (int)value;
}

void stopMotors() {
  encoderLeft.setTarPWM(0);
  encoderRight.setTarPWM(0);
  encoderLeft.setMotorPwm(0);
  encoderRight.setMotorPwm(0);
}

bool turn(unsigned long ct, float goal, bool init = false) {
  static unsigned long lastTime = 0;
  const unsigned long rate = 20;

  static double zAngleGoal = 0.0;
  static double previousError = 0.0;
  static double errorSum = 0.0;
  float stop = 2.0;

  const double kp = 2.0;
  const double ki = 0.5;
  const double kd = 5.0;

  if (init) {
    lastTime = ct;
    errorSum = 0.0;
    zAngleGoal = zAngle + goal;
    previousError = goal;

    return false;
  }

  if (ct - lastTime < rate) return false;
  
  lastTime = ct;

  double error = zAngleGoal - zAngle;
  if (fabs(error) <= stop) {
    stopMotors();
    return true;
  } 

  errorSum += error;

  double output = kp * error + ki * errorSum + kd * (error - previousError);

  previousError = error;

  int pivotSpeed = limitSpeed(output, speed);
  
  encoderLeft.setTarPWM(pivotSpeed);
  encoderRight.setTarPWM(pivotSpeed);
  
  return false;
}


void stateManager(unsigned long ct){
  switch (currentState){
    case ATTENTE:
      attenteState(ct);
      break;
    case CALIBRATION:
      calibrationState(ct);
      break;
    case DEMARRAGE:
      demarrageState(ct);
      break;
    case RECHERCHE_DE_LIGNE:
      rechercheDeLigneState(ct);
      break;
    case SUIVI_DE_LIGNE:
      suiviDeLigneState(ct);
      break;
    case VIRAGE:
      virageState(ct);
      break;
    case APPROCHE_DU_COLIS:
      approcheDuColisState(ct);
      break;
    case DEMI_TOUR:
      demiTourState(ct);
      break;
    case ATTENTIF:
      attentifState();
      break;
    case VERIFICATION:
      verificationState(ct);
      break;
    case STATIONNEMENT:
      stationnementState(ct);
      break;
    case MANUEL:
      manuelState(ct);
      break;
    case TERMINE:
      termineState(ct);
      break;
    case SEARCH_LINE_BACKWARD:
      searchLineBackwardState(ct);
      break;
    case GO_PARKING:
      goParkingState(ct);
      break;
    case PARK:
      parkState(ct);
      break;
  }
}

void attenteState(unsigned long ct){
  static bool firstTime = true;
  if (firstTime){
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    sendStateTelemetry(ct);
  }

  bool transition = requestedState != currentState;
  if (transition){
    firstTime = true;
    currentState = requestedState;
  }
}

void calibrate(){
  for (int i = 0; i < NB_IR; i++) {
    if (sensors[i].value < sensors[i].minVal){
      sensors[i].minVal = sensors[i].value;
    }
    if (sensors[i].value > sensors[i].maxVal){
      sensors[i].maxVal = sensors[i].value;
    }
  }
}

void calibrationState(unsigned long ct){
  int completeTurn = 360;
  static bool firstTime = true;

  if (firstTime){
    speed = 65;
    Serial.print("État: ");
    Serial.println(currentState);
    turn(ct, completeTurn, true);
    firstTime = false;
    sendStateTelemetry(ct);
  }

  calibrate();

  bool transitionTurn = turn(ct, completeTurn);
  if (transitionTurn){
    firstTime = true;
    requestedState = ATTENTE;
    currentState = ATTENTE;
  }
}

void ledLoopTask(){
  static float j;
  static float f;
  static float k;

  for (uint8_t t = 0; t < LEDNUM; t++ )
  {
    uint8_t red = 8 * (1 + sin(t / 2.0 + j / 4.0) );
    uint8_t green = 8 * (1 + sin(t / 1.0 + f / 9.0 + 2.1) );
    uint8_t blue = 8 * (1 + sin(t / 3.0 + k / 14.0 + 4.2) );
    led.setColorAt( t, red, green, blue );
  }
  led.show();

  j += random(1, 6) / 6.0;
  f += random(1, 6) / 6.0;
  k += random(1, 6) / 6.0;
}

void demarrageState(unsigned long ct){
  static bool firstTime = true;
  static int steps = 0;
  static unsigned long lt = 0;
  static int rate = 3000;

  if (firstTime){
    firstTime = false;
    sendStateTelemetry(ct);
    lt = ct;
  }

  switch (steps){
    case 0:
      if (ct - lt < rate){
        ledLoopTask();
      }else{
        Serial.println("3");
        rate = 1000;
        lt = ct;
        steps = 1;
      }
      break;
    case 1:
      if (ct - lt < rate){
        led.setColor(200,0,0);
      }else{
        Serial.println("2");
        lt = ct;
        steps = 2;
      }
      break;
    case 2:
      if (ct - lt < rate){
        led.setColor(100,100,0);
      }else{
        Serial.println("1");
        lt = ct;
        steps = 3;
      }
      break;
    case 3:
      if (ct - lt < rate){
        led.setColor(0,200,0);
      }else{
        Serial.println("GO");
        lt = ct;
        steps = 0;
        missionInProgress = true;
        missionStarted = true;
        shutAllLeds();
        firstTime = true;
        currentState = RECHERCHE_DE_LIGNE;
      }
      break;
  }
  led.show();
}

void rechercheDeLigneState(unsigned long ct){
  static bool firstTime = true;
  int dir = 1;
  if (firstTime){
    sendStateTelemetry(ct);
    speed = 80;
    firstTime = false;
    goStraight(dir, true);
  }

  goStraight(dir);
  
  for (int i = 0; i < NB_IR; i++){
    int seuil = (sensors[i].minVal + sensors[i].maxVal) / 2;
    if (sensors[i].value < seuil){
      stopMotors();
      firstTime = true;
      currentState = hasPackage ? SUIVI_DE_LIGNE : VIRAGE;
      return;
    }
  }

}

int readNormalizedSensor(int index){
  return ((sensors[index].value - sensors[index].minVal) * 1.0) / (sensors[index].maxVal - sensors[index].minVal) * 1000.0;
}

void normalizeValues(){
  for (int i = 0; i < NB_IR; i++){
    sensors[i].normalizedValue = readNormalizedSensor(i);
  }
}

float getLinePosition(){
  float numerator = 0;
  float denominator = 0;

  for (int i = 0; i < NB_IR; i++){
    numerator += sensors[i].normalizedValue * (i - 2);
    denominator += sensors[i].normalizedValue;
  }

  float position = numerator / denominator * 1000;
  return position;
}

float computePID(float position, float consigne = 0.0f) {
    static float kp = 0.35;
    static float ki = 0.01; 
    static float kd = 2;  

    static float integral = 0;
    static float derivative = 0;
    static float lastError = 0;

    float error = position - consigne;

    integral += error;

    const float integralLimit = MAX_PWM;

    integral = constrain(integral, -integralLimit, integralLimit);

    derivative = error - lastError;
    lastError = error;

    float output = kp * error + ki * integral + kd * derivative;

    return output;
}

void setAdjustment(float adjustment){
  encoderLeft.setTarPWM(speed - adjustment);
  encoderRight.setTarPWM(-speed - adjustment);
}

void followLine(){
  float consigne = 0.0f;
  normalizeValues();

  float position = getLinePosition();

  float adjustment = computePID(position, consigne);

  setAdjustment(adjustment);
}

bool isLineLost(){
  for (int i = 0; i < NB_IR; i++){
    int seuil = (sensors[i].minVal + sensors[i].maxVal) / 2;
    if (sensors[i].value < seuil){
      return false;
    }
  }
  return true;
}


void suiviDeLigneState(unsigned long ct){ 
  static bool firstTime = true;
  int distanceThreshold = 50;
  static unsigned long lineLostTime = 0;
  static bool lineLostTimerStarted = false;
  int rate = 2000;
  
  if (firstTime){
    speed = 55;
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    sendStateTelemetry(ct);
  }

  bool transitionLost = isLineLost();

  if (transitionLost){
    if (!lineLostTimerStarted){
      lineLostTime = ct;
      lineLostTimerStarted = true;
    }

    if (ct - lineLostTime >= rate){
      currentState = SEARCH_LINE_BACKWARD;
      lineLostTimerStarted = false;
      firstTime = true;
      stopMotors();
      return;
    }
  } 
  else {
    lineLostTimerStarted = false;
  }

  followLine();

  bool transitionColis = distance <= distanceThreshold && !hasPackage;
  if (transitionColis){
    hasPackage = true;
    firstTime = true;
    currentState = APPROCHE_DU_COLIS;
  }

  bool transitionVerif = isEndOfLine();
  if (transitionVerif){
    stopMotors();
    checkpoint++;
    turnOnLedAt(checkpoint);
    sendCheckpointTelemetry(ct);
    currentState = VERIFICATION;
  }
  
  bool transitionStop = requestedState == ATTENTE;
  if (transitionStop){
    stopMotors();
    firstTime = true;
    currentState = requestedState;
  }
}

void virageState(unsigned long ct){
  int toGo = 10;
  double dist = toGo / CIRC_WHEEL * TICK_TOUR;
  int angle = 90;
  int direction = -1;
  static bool firstTime = true;

  if (firstTime){
    speed = 65;
    encoderLeft.move(dist);
    encoderRight.move(-dist);
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    sendStateTelemetry(ct);
  }  

  angle = angle * direction;

  if (encoderLeft.isTarPosReached() && encoderRight.isTarPosReached()){
    static bool ftTurn = true;
    if (ftTurn){
      turn(ct, angle, true);
      ftTurn = false;
    }

    bool transition = turn(ct, angle);
    if (transition){
      stopMotors();
      ftTurn = true;
      firstTime = true;
      currentState = SUIVI_DE_LIGNE;
    }
  }
}

void turnOnLedsToIndex(int start, int end, int red, int green, int blue){
  if (start > end){
    int temp = start;
    start = end;
    end = temp;
  }

  for (int i = start; i <= end; i++){
    led.setColor(i, red, green, blue);
  }
  led.show();
}

void approcheDuColisState(unsigned long ct){
  static bool firstTime = true;
  int distanceThreshold = 20;
  int dir = 1;
  if (firstTime){
    checkpoint++;
    turnOnLedAt(checkpoint);
    sendCheckpointTelemetry(ct);
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    sendStateTelemetry(ct);
    goStraight(dir, true);
  }

  goStraight(dir);

  bool transition = distance <= distanceThreshold;
  if (transition){
    hasPackage = true;
    firstTime = true;
    stopMotors();
    currentState = DEMI_TOUR;
    turnOnLedsToIndex(12, 7, 150, 25, 0);
    checkpoint++;
    turnOnLedAt(checkpoint);
    sendCheckpointTelemetry(ct);
  }
}

void demiTourState(unsigned long ct){
  static bool firstTime = true;
  if (firstTime){
    speed = 65;
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    turn(ct, TURN_180, true);
    sendStateTelemetry(ct);
  }


  bool transition = turn(ct, TURN_180);
  if (transition){
    firstTime = true;
    currentState = RECHERCHE_DE_LIGNE;
  }

  bool transitionStop = requestedState == ATTENTE;
  if (transitionStop){
    stopMotors();
    firstTime = true;
    currentState = requestedState;
  }
}

bool isEndOfLine(){
  for (int i = 0; i < NB_IR; i++){
    int seuil = (sensors[i].minVal + sensors[i].maxVal) / 2;
    if (sensors[i].value > seuil){
      return false;
    }
  }
  return true;
}

void attentifState(){}

void verificationState(unsigned long ct){
  static int direction = 1;
  int toGo = 5;
  double dist = toGo / CIRC_WHEEL * TICK_TOUR;

  static int obstacleCount = 0;
  static bool firstTime = true;
  static int angle = TURN_90 * direction;
  static bool once = true;
  if (firstTime){
    speed = 65;
    if (once){
      encoderLeft.move(dist);
      encoderRight.move(-dist);
      once = false;
    }
    Serial.print("État: ");
    Serial.println(currentState);
    turn(ct, angle, true);
    firstTime = false;
    sendStateTelemetry(ct);
  }

  if (encoderLeft.isTarPosReached() && encoderRight.isTarPosReached()){
    bool turnDone = turn(ct, angle);
    if (turnDone){
      if (distance <= 30){
        obstacleCount++;
        firstTime = true;
        angle = TURN_180 * -direction;
      }else{
        obstacleCount = 0;
        once = true;
        firstTime = true;
        angle = TURN_90 * direction;
        currentState = SUIVI_DE_LIGNE;
      }
    }
  }

  bool transitionStationnement = obstacleCount == 2;
  if (transitionStationnement){
    obstacleCount = 0;
    firstTime = true;
    once = true;
    currentState = STATIONNEMENT;
  }
}

void stationnementState(unsigned long ct){
  static bool firstTime = true;
  int direction = 1;
  int angle = TURN_90 * direction;
  int toGo = 5;
  double dist = toGo / CIRC_WHEEL * TICK_TOUR;
  if (firstTime){
    firstTime = false;
    Serial.print("État: ");
    Serial.println(currentState);
    turn(ct, angle, true);
    sendStateTelemetry(ct);
  }

  bool transition = turn(ct, angle);
  if (transition){
    firstTime = true;
    currentState = PARK;
  }
}

void parkState(unsigned long ct){
  static bool firstTime = true;
  int toGo = 25;
  double dist = toGo / CIRC_WHEEL * TICK_TOUR;
  if (firstTime){
    firstTime = false;
    encoderLeft.move(dist);
    encoderRight.move(-dist);
  }

  bool transition = encoderLeft.isTarPosReached() && encoderRight.isTarPosReached();
  if (transition){
    hasPackage = false;
    turnOnLedsToIndex(12, 7, 0, 100 , 0);
    checkpoint++;
    turnOnLedAt(checkpoint);
    sendCheckpointTelemetry(ct);
    firstTime = true;
    currentState = MANUEL;
  }
}

void manualStateManager(){
  switch(curManState){
    case FORWARD:
      forward();
      break;
    case BACKWARD:
      backward();
      break;
    case RIGHT:
      right();
      break;
    case LEFT:
      left();
      break;
    case STOP:
      stop();
      break;
  }
}

void forward(){
  static bool firstTime = true;
  int dir = 1;
  if (firstTime){
    speed = 100;
    firstTime = false;
    goStraight(dir, true);
  }

  goStraight(dir);

  bool transition = requestedManState != curManState;
  if (transition){
    curManState = requestedManState;
    firstTime = true;
  }
}

void left(){
  static bool firstTime = true;
  int dir = -1;
  if (firstTime){
    speed = 65;
    firstTime = false;
  }

  encoderLeft.setTarPWM(speed * dir);
  encoderLeft.setTarPWM(speed * dir);

  
  bool transition = requestedManState != curManState;
  if (transition){
    curManState = requestedManState;
    firstTime = true;
  }
}

void backward(){
  static bool firstTime = true;
  int dir = -1;
  if (firstTime){
    speed = 100;
    firstTime = false;
    goStraight(dir, true);
  }

  goStraight(dir);

  bool transition = requestedManState != curManState;
  if (transition){
    curManState = requestedManState;
    firstTime = true;
  }
}

void right(){
  static bool firstTime = true;
  int dir = 1;
  if (firstTime){
    speed = 65;
    firstTime = false;
  }

  encoderLeft.setTarPWM(speed * dir);
  encoderLeft.setTarPWM(speed * dir);

  
  bool transition = requestedManState != curManState;
  if (transition){
    curManState = requestedManState;
    firstTime = true;
  }
}

void stop(){
  static bool firstTime = true;
  if (firstTime){
    firstTime = false;
    stopMotors();
  }

  
  bool transition = requestedManState != curManState;
  if (transition){
    curManState = requestedManState;
    firstTime = true;
  }
}

void manuelState(unsigned long ct){
  static bool firstTime = true;
  if (firstTime){
    Serial.print("État: ");
    Serial.println(currentState);
    firstTime = false;
    sendStateTelemetry(ct);
  }

  manualStateManager();

  bool transitionStop = requestedState == ATTENTE;
  if (transitionStop){
    stopMotors();
    currentState = requestedState;
  }

  bool transitionPark = requestedState == GO_PARKING;
  if (transitionPark){
    currentState = requestedState;
  }
}

void termineState(unsigned long ct){
  static bool firstTime = true;
  if (firstTime){
    firstTime = false;
    sendStateTelemetry(ct);
  }

  ledLoopTask();
}

void searchLineBackwardState(unsigned long ct){
  static bool firstTime = true;
  static unsigned long stopBackwardTime = 0;
  if (firstTime){
    firstTime = false;
    stopBackwardTime = ct + 2000;
    turn(ct, 360, true);
  }

  
  encoderLeft.setTarPWM(-60);
  encoderRight.setTarPWM(60);

  for (int i = 0; i < NB_IR; i++){
    int seuil = (sensors[i].minVal + sensors[i].maxVal) / 2;
    if (sensors[i].value < seuil){
      firstTime = true;
      currentState = SUIVI_DE_LIGNE;
      return;
    }
  }
}

void goParkingState(unsigned long ct){
  int threshold = 10;
  int direction = 1;
  static bool firstTime = true;
  if (firstTime){
    speed = 55;
    firstTime = false;
    goStraight(direction, true);
  }
  
  static bool once = true;
  static bool stop = false;
  if (distance <= threshold){
    stopMotors();
    if (once){
      checkpoint++;
      sendCheckpointTelemetry(ct);
      once = false;
    }
    stop = true;
  }

  if (!stop){
    goStraight(direction);
  }

  bool transitionStop = requestedState == ATTENTE;
  if (transitionStop){
    stopMotors();
    firstTime = true;
    currentState = TERMINE;
  }
}



