#include <Wire.h>
#include <Adafruit_LSM6DS3.h>

Adafruit_LSM6DS3 lsm6ds3;

// --- PINES DE MOTORES ---
const int AIN1 = 14;
const int AIN2 = 12;
const int PWMA = 13; 
const int BIN1 = 27;
const int BIN2 = 26;
const int PWMB = 25; 
// --- PINES SENSORES ---
const int SB = 33;
const int SR = 35;
const int SL = 32;
const int SP = 34;
// --- PINES RODILLO ---
const int ROD1 = 5;
const int ROD2 = 18;
const int PWMR = 19;
// --- PINES SOLENOIDE ---
const int SOLENOIDE = 4;
const int PWMSOLE = 2;


// --- VARIABLES DEL SENSOR ---
uint32_t timer; // TIEMPO ACTUAL
float dt; // --- TIEMPO TRANSCURRIDO ---
float yaw = 0.0; 
float gyroZ_bias = 0.0; 

// --- CONFIGURACIÓN DEL CONTROLADOR PID ---
float Kp = 2.0;  // Fuerza principal
float Ki = 0.5;  // Empujón para errores pequeños acumulados
float Kd = 0;  // Freno (Le puse un poco para que no oscile tanto al llegar)

float error_previo = 0.0;
float error_integral = 0.0;
float error;
const int POTENCIA_MAX = 255; //Creo que no se usan.
const int POTENCIA_MID = 150; 
const float TOLERANCIA = 1.0; 
/*
----------------------------------------------------------------------------------------------------
|  Variables de comunicacion |
----------------------------------------------------------------------------------------------------
*/
bool chat = false, pelotaDetectada = false, azulDetectada = false, amarillaDetectada = false, sueloDetectado = false;
int px_pelota, dist_pelota;
int px_azul, dist_azul;
int px_amarilla, dist_amarilla;
bool centro_libre;
int izq_libre, der_libre;
// Angulo a seguir, si quieres que el robot vaya a un angulo, solo tienes que cambiar este angulo en el bloque de comportamiento (por si lo lees, isaias)
float angulo = 0,angulo_pelota=0;
int direccion_pelota=0;
void setup() {
  Serial.begin(115200);
  
  // --- NUEVO: Evita que la lectura de la cámara congele al giroscopio ---
  Serial.setTimeout(5); 

  if (!Serial) ESP.restart();
  //INICIO MOTORES
  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  Derecha(0);
  Izquierda(0);
  //INICIO SENSORES
  pinMode(SB, INPUT); pinMode(SL, INPUT); pinMode(SR, INPUT); pinMode(SP, INPUT);
  //INICIO RODILLO Y SOLENOIDE
  pinMode(SOLENOIDE, OUTPUT); pinMode(PWMSOLE, OUTPUT);
  pinMode(ROD1, OUTPUT); pinMode(ROD2, OUTPUT); pinMode(PWMR, OUTPUT);
  
  if (!lsm6ds3.begin_I2C()) ESP.restart();
  lsm6ds3.setGyroRange(LSM6DS_GYRO_RANGE_250_DPS);

  // --- CALIBRACIÓN DE BIAS ---
  delay(100);
  float sumZ = 0;
  for (int i = 0; i < 500; i++) {
    sensors_event_t accel, gyro, temp;
    lsm6ds3.getEvent(&accel, &gyro, &temp);
    sumZ += (gyro.gyro.z * 180.0 / PI);
    delay(4);
  }
  gyroZ_bias = sumZ / 500.0;
  delay(100);

  timer = micros(); 
}

void loop() {
  //lecutas de sensores
  bool BACK = digitalRead(SB);
  bool LEFT = digitalRead(SL);
  bool RIGHT = digitalRead(SR);
  bool PELOTA = !digitalRead(SP); 

  // 1. LECTURA DEL SENSOR gyro 
  sensors_event_t accel, gyro, temp;
  lsm6ds3.getEvent(&accel, &gyro, &temp);
  dt = (float)(micros() - timer) / 1000000.0;
  timer = micros();
  // Evitar que un dt gigante (por lag) arruine el cálculo
  if (dt > 0.1) dt = 0.1; 
  float gyroZrate = (gyro.gyro.z * 180.0 / PI) - gyroZ_bias; 
  if (abs(gyroZrate) > 0.15) { 
    yaw += (gyroZrate * dt);
  }
  // ------------ COMUNICACIÓN CON LA CÁMARA ------------
  chat = false;
  if (Serial.available() > 0) {
    chat = true;
    String entrada = Serial.readStringUntil('\n');
    entrada.trim(); // Limpia espacios y saltos de línea extra (\r)

    if (entrada.length() > 0) {
      String datos[9]; // Arreglo para guardar los 9 fragmentos
      int start = 0;
      int end = entrada.indexOf(',');
      int indice = 0;

      // 1. EXTRAER TODOS LOS DATOS SEPARADOS POR COMA
      while (end != -1 && indice < 9) {
        datos[indice] = entrada.substring(start, end);
        start = end + 1;
        end = entrada.indexOf(',', start);
        indice++;
      }
      // Si la cámara no envía coma al final, guardamos el último dato
      if (indice < 9) {
        datos[indice] = entrada.substring(start);
      }

      // 2. PROCESAR LA PELOTA (Índices 0 y 1)
      if (datos[0] != "X") {
        pelotaDetectada = true;
        digitalWrite(2, HIGH); // LED de pelota detectada
        px_pelota = datos[0].toInt();
        dist_pelota = datos[1].toInt();
        if (px_pelota>0) direccion_pelota=1;
        else if (px_pelota==0) direccion_pelota=0;
        else direccion_pelota=-1;
        
        
      } else {
        pelotaDetectada = false;
        digitalWrite(2, LOW);
      }

      // 3. PROCESAR PORTERÍA AZUL (Índices 2 y 3)
      if (datos[2] != "X") {
        azulDetectada = true;
        px_azul = datos[2].toInt();
        dist_azul = datos[3].toInt();
        angulo_pelota=yaw+px_azul*0.33;
      } else {
        azulDetectada = false;
      }

      // 4. PROCESAR PORTERÍA AMARILLA (Índices 4 y 5)
      if (datos[4] != "X") {
        amarillaDetectada = true;
        px_amarilla = datos[4].toInt();
        dist_amarilla = datos[5].toInt();
      } else {
        amarillaDetectada = false;
      }

      // 5. PROCESAR SUELO Y OBSTÁCULOS (Índices 6, 7 y 8)
      if (datos[6] != "X") {
        sueloDetectado = true;
        centro_libre = datos[6].toInt(); // Será 1 (true) o 0 (false)
        
        if (datos[7] != "X") izq_libre = datos[7].toInt();
        else izq_libre = -1; // -1 puede significar que ese lado está bloqueado
        
        if (datos[8] != "X") der_libre = datos[8].toInt();
        else der_libre = -1;
      } else {
        sueloDetectado = false;
      }
    }
  }
  
  /*
  ----------------------------------------------------------------------------------------------------
  |  De aqui en adelante será unicamente tratar los datos que ya tenemos y hacer la logica del robot |
  ----------------------------------------------------------------------------------------------------
  */
  int vel;
  error = angulo_pelota-yaw;

  Serial.println(px_pelota);
  if (pelotaDetectada&&(error<1)){ //Buscar pelota
    vel=0;
  }else{
    vel=0;
  }

  if(PELOTA) vel=0;
  // Enviamos la velocidad base y el error al controlador de motores
  MotoresPID(vel, error);
}


// --------- Movimiento ---------
void MotoresPID(int vel_base, float error) {
  // ----------- CALCULAMOS PID ---------------
  float P = error * Kp;
  
  error_integral += (error * dt);
  error_integral = constrain(error_integral, -70, 70); // Limite Anti-Windup
  float I = error_integral * Ki;
  
  float D = ((error - error_previo) / dt) * Kd;
  error_previo = error;
  
  float salida_PID = P + I + D;
  // -----------

  // Mezclamos la velocidad base con la corrección del PID
  int vel_der = vel_base - salida_PID;
  int vel_izq = vel_base + salida_PID;

  Derecha(vel_der);
  Izquierda(vel_izq);
}

void Derecha(int vel){
  int pwm = abs(vel);
  pwm = constrain(pwm, 0, 255); // Evitar números inválidos en PWM

  if(vel > 0){
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
  } else if(vel == 0){
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, LOW);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
  }
  analogWrite(PWMA, pwm);
}

void Izquierda(int vel){
  int pwm = abs(vel);
  pwm = constrain(pwm, 0, 255); // Evitar números inválidos en PWM

  if(vel > 0){
    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);
  } else if(vel == 0){
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, LOW);
  } else {
    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);
  }
  analogWrite(PWMB, pwm);
}