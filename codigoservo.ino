#include <ESP32Servo.h>
#include <Wire.h>    
#include "Adafruit_VL53L0X.h"

Servo myservo;
int servoPin = 13;
Adafruit_VL53L0X lox = Adafruit_VL53L0X();



// PID 
double Kp = 10;   
double Ki = 0.3;   
double Kd = 0.2;   

// PID variables
double setpoint = 15; 
double input = 0;      
double output = 0;     
double lastError = 0;
double integral = 0;
unsigned long lastTime = 0;

// Anti-windup 
const double MAX_INTEGRAL = 200.0;

void setup() {
  Serial.begin(115200);
  delay(50);
  myservo.attach(servoPin);
  lastTime = millis();
    if (!lox.begin()) {
    Serial.println(F("Error al iniciar VL53L0X"));
    while(1);
  }

  Serial.println("PID serial control inicializado.");
  printStatus();
}

const int sensorPin = 25;
float lecturaSensor = 0;
float distanciaBola = 0;

const int TABLE_ENTRIES = 12;
const int INTERVAL  = 250;
static int distanceArr[TABLE_ENTRIES] = {150,140,130,100,60,50,40,35,30,25,20,15};
int getDistance(int mV) {
  if (mV > INTERVAL * TABLE_ENTRIES - 1)      return distanceArr[TABLE_ENTRIES - 1];
  else {
    int index = mV / INTERVAL;
    float frac = (mV % 250) / (float)INTERVAL;
    return distanceArr[index] - ((distanceArr[index] - distanceArr[index + 1]) * frac);
  }
}


// --- Serial command parser ---
void handleSerialCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;
  cmd.toLowerCase();
  cmd.replace(',', '.'); // aceptar coma decimal por si acaso

  int sp = cmd.indexOf(' ');
  String key = (sp == -1) ? cmd : cmd.substring(0, sp);
  String rest = (sp == -1) ? "" : cmd.substring(sp + 1);
  rest.trim();

  if (key == "kp" || key == "p") {
    double v = rest.toFloat();
    Kp = v;
    Serial.print("Kp seteado a ");
    Serial.println(Kp, 6);
  } else if (key == "ki" || key == "i") {
    double v = rest.toFloat();
    Ki = v;
    Serial.print("Ki seteado a ");
    Serial.println(Ki, 12);
  } else if (key == "kd" || key == "d") {
    double v = rest.toFloat();
    Kd = v;
    Serial.print("Kd seteado a ");
    Serial.println(Kd, 12);
  } else if (key == "pid") {
    // formato: pid <Kp> <Ki> <Kd>
    double a = 0, b = 0, c = 0;
    int found = sscanf(rest.c_str(), "%lf %lf %lf", &a, &b, &c);
    if (found >= 1) Kp = a;
    if (found >= 2) Ki = b;
    if (found >= 3) Kd = c;
    Serial.print("PID seteado -> Kp=");
    Serial.print(Kp,6);
    Serial.print(" Ki=");
    Serial.print(Ki,12);
    Serial.print(" Kd=");
    Serial.println(Kd,12);
  } else if (key == "sp" || key == "setpoint") {
    double v = rest.toFloat();
    setpoint = v;
    Serial.print("Setpoint seteado a ");
    Serial.println(setpoint, 3);
  } else if (key == "status" || key == "print") {
    printStatus();
  } else if (key == "help") {
    Serial.println(F("Comandos:"));
    Serial.println(F("  kp <valor>        -> setea Kp"));
    Serial.println(F("  ki <valor>        -> setea Ki"));
    Serial.println(F("  kd <valor>        -> setea Kd"));
    Serial.println(F("  pid <Kp> <Ki> <Kd>-> setea los 3 a la vez"));
    Serial.println(F("  sp <valor>        -> setea setpoint"));
    Serial.println(F("  status            -> imprime valores actuales"));
    Serial.println(F("  help              -> muestra esto"));
  } else {
    Serial.print("Comando desconocido: ");
    Serial.println(cmd);
    Serial.println("Usa 'help' para ver comandos.");
  }
}

void printStatus() {
  Serial.println("=== PID STATUS ===");
  Serial.print("Kp = "); Serial.println(Kp, 6);
  Serial.print("Ki = "); Serial.println(Ki, 12);
  Serial.print("Kd = "); Serial.println(Kd, 12);
  Serial.print("Setpoint = "); Serial.println(setpoint, 3);
  Serial.println("==================");
}
double lecturas = 0;
double lastLectura = 0;
void loop() {
  // Lectura de comandos serial 
  if (Serial.available() > 0) {
    String line = Serial.readStringUntil('\n');
    handleSerialCommand(line);
    // limpiamos buffer por si queda basura
    while (Serial.available()) Serial.read();
  }

  // calculamos tiempo de diferencia 
  unsigned long now = micros();
  double deltaTime = (now - lastTime) / 1000000.0;
  // TODO IF no
  if(deltaTime < 0.000002){return;}
  lastTime = now;

  VL53L0X_RangingMeasurementData_t measure;
  lox.rangingTest(&measure, false); 
  
  //float lecturaspre = (measure.RangeMilliMeter / 10)-5;
  //if(lecturaspre<50){
  //  lecturas = 0.7*lecturas + 0.3*lecturaspre;

  //}
  lecturas = (measure.RangeMilliMeter / 10.0)-3.0;
  int error = (int)(lecturas-setpoint );
  //Serial.print("Referencia (SP): "); Serial.println(setpoint);
  //Serial.print("Medida: "); Serial.println(lecturas);
  //Serial.print("Error: "); Serial.println(error);

  integral += error * deltaTime;
  // anti-windup
  if (integral > MAX_INTEGRAL) integral = MAX_INTEGRAL;
  else if (integral < -MAX_INTEGRAL) integral = -MAX_INTEGRAL;

  // termino derivativo
  double derivative = (lecturas - lastLectura) / deltaTime;
  lastLectura = lecturas;
  // PID formula 
  output = (Kp * error) + (Ki * integral) + (Kd * derivative);
  //Serial.print("PID raw output: "); Serial.println(output, 6);
  output = constrain(output, -60, 60);

  // Ajuste para servo: centro en 90
  double servoAngle = output + 90.0;

  // rango 
  if (servoAngle < 0.0) servoAngle = 0.0;
  if (servoAngle > 180.0) servoAngle = 180.0;

  Serial.println("Referencia:"+String(setpoint));
  Serial.println("Salida:"+ String(lecturas));
    Serial.println("max:"+ String(24));
Serial.println("min:"+ String(0));
  myservo.write((int)servoAngle);

  lastError = error;
}