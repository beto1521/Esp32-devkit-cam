#include "esp_camera.h"

// ===========================
// CONFIGURACIÓN DE PINES ESP32-CAM
// ===========================
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// --- PIN DEL LED INDICADOR ---
const int LED = 33; // LED rojo trasero (Lógica invertida)

/* =========================================
  Variables hsv:
  [0] -> Pelota
  [1] -> Porteria azul
  [2] -> Porteria amarilla
  [3] -> Suelo Verde
/ ================0======1======2=======3===*/
float hmin[] = { 40.0, 165.0,  50.0, 100.0}; 
float hmax[] = { 72.0, 180.0,  80.0, 140.0};
float smin[] = { 0.60,  0.60,  0.65,  0.00}; 
float smax[] = { 1.00,  1.00,  0.80,  1.00};
float vmin[] = { 0.40,  0.00,  0.60,  0.50}; 
float vmax[] = { 1.00,  0.80,  0.84,  1.00};

// =========================================
// Variables para trabajar datos y enviarlos
// =========================================
int AnchoPX = 10;
int proporcion[] = {780,800,800};
int histograma[160];
bool histbool[160];
int PX[3], Dist[3]; //Coordenada y distancia de los objetos
int xmin[] = {160,160,160}, xmax[] = {0,0,0};
bool ladoDerOk = false, ladoIzqOk = false;
int IZQ, DER; //Variables para esquivar obstaculos
bool Centro,Suelo;  //Centro libre, medicion de suelo posible


// ===========================
// ||Cambio de tipo de color||
// ===========================
void rgb2hsv(uint8_t r, uint8_t g, uint8_t b, float &h, float &s, float &v) {
    float rd = r / 255.0; float gd = g / 255.0; float bd = b / 255.0;
    float maxV = max(rd, max(gd, bd)), minV = min(rd, min(gd, bd));
    float diff = maxV - minV;
    v = maxV;
    s = (maxV == 0) ? 0 : diff / maxV;
    if (diff == 0) h = 0;
    else {
        if (maxV == rd) h = 60 * fmod(((gd - bd) / diff), 6);
        else if (maxV == gd) h = 60 * ((bd - rd) / diff + 2);
        else if (maxV == bd) h = 60 * ((rd - gd) / diff + 4);
    }
    if (h < 0) h += 360;
}
// =================================
// ||Deteccion del color del pixel||
// =================================
bool ispixel(float n, float min, float max) {
  if (min <= max) return (n >= min && n <= max);
  else return (n >= min || n <= max); 
}
// ===========================
// FUNCIONES DE PROCESAMIENTO
// ===========================
void procesarImagen(uint8_t *buf, size_t len) {
  long suma_x[] = {0,0,0,0};
  int cantidad_pixeles[] = {0,0,0,0};
  int x = -1;
  for (size_t i = 0; i < len; i += 2) {
    x++;
    if (x==160) {x=0;i+=320-2; if(i>len) break;}
    uint16_t pixel = (buf[i] << 8) | buf[i + 1];
    uint8_t r_8 = ((pixel >> 11) & 0x1F) << 3;
    uint8_t g_8 = ((pixel >> 5) & 0x3F) << 2;
    uint8_t b_8 = (pixel & 0x1F) << 3;

    float h, s, v;
    rgb2hsv(r_8, g_8, b_8, h, s, v);
    if(ispixel(h, hmin[3], hmax[3]) && ispixel(s, smin[3], smax[3]) && ispixel(v, vmin[3], vmax[3])){
      histograma[x]++;
      cantidad_pixeles[3]++;
    }else for(int obj=0;obj<3;obj++){
      if (ispixel(h, hmin[obj], hmax[obj]) && ispixel(s, smin[obj], smax[obj]) && ispixel(v, vmin[obj], vmax[obj])) {
        suma_x[obj] += x;
        cantidad_pixeles[obj]++;
        xmin[obj]=min(xmin[obj],x);
        xmax[obj]=max(xmax[obj],x);
        break;
      }
    }
  }
  for(int obj=0;obj<3;obj++){
    if (cantidad_pixeles[obj] > 10) { 
      PX[obj] = suma_x[obj] / cantidad_pixeles[obj];
    } else {
      PX[obj] = -1;
    }
  }
  ladoDerOk = false;
  ladoIzqOk = false;
  if(cantidad_pixeles[3] > 200){
    int promhist = cantidad_pixeles[3]/160;
    for(int i=0;i<160;i++){
      if(histograma[i]>promhist) histbool[i]=true;
    }
    int pxizq = 0, pxder = 0;
    for(int i=0; i<80; i++){
      if(histbool[79-i]) pxizq++; // Cubre del 79 al 0
      else pxizq = 0;
      if(histbool[80+i]) pxder++; // Cubre del 80 al 159
      else pxder = 0;
      if ((pxizq+pxder == AnchoPX)&&i<(AnchoPX/2)+1){
        IZQ = 0;
        DER = 0;
        Centro = true;
        ladoIzqOk = true;
        ladoDerOk = true;
        break;
      }
      if(pxizq == AnchoPX && !ladoIzqOk){
      IZQ = 80-i+(AnchoPX/2);
      ladoIzqOk = true;
      if(ladoDerOk) break;
      }
      if(pxder == AnchoPX && !ladoDerOk){
      DER = 80+i-(AnchoPX/2);
      ladoDerOk = true;
      if(ladoIzqOk) break;
      }
    }
    Suelo = true;
  }else{
    Suelo = false;
  }
}
// ===========================
// CONFIGURACIÓN INICIAL
// ===========================
void setup() {
  Serial.begin(115200);

  // Inicializar LED apagado
  pinMode(LED, OUTPUT);
  digitalWrite(LED, LOW);

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM; config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM; config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM; config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM; config.pin_vsync = VSYNC_GPIO_NUM; config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM; config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM; config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  
  // QQVGA (160x120)
  config.pixel_format = PIXFORMAT_RGB565; 
  config.frame_size = FRAMESIZE_QQVGA; 
  config.fb_count = 1;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    delay(100);digitalWrite(LED, HIGH);
    delay(100);digitalWrite(LED, LOW);
    delay(100);digitalWrite(LED, HIGH);
    delay(100);digitalWrite(LED, LOW);
    delay(100);digitalWrite(LED, HIGH);
    delay(100);digitalWrite(LED, LOW);
    ESP.restart(); //Reiniciamos si no tuvo conexion con la camara
  }
  sensor_t * s = esp_camera_sensor_get();
  if (s) {
    // 1. Apagar Exposición Automática (AEC)
    s->set_exposure_ctrl(s, 0); 
    s->set_aec2(s, 0);          
    s->set_aec_value(s, 300);   // Valor fijo de exposición (Prueba entre 200 y 600)

    // 2. Apagar Control Automático de Ganancia (AGC)
    s->set_gain_ctrl(s, 0);     
    s->set_agc_gain(s, 0);      // Valor de ganancia fijo (0 a 30)

    // 3. Apagar Balance de Blancos Automático (AWB)
    s->set_whitebal(s, 0);      
    s->set_awb_gain(s, 0);      
    s->set_wb_mode(s, 0);       // 0 = Automático apagado, 1 = Soleado, 2 = Nublado, etc.
  }
  //Encendemosy apagamos el led dos veces para representar un buen inicio.
  digitalWrite(LED, HIGH);
  delay(50);
  digitalWrite(LED, LOW);
  delay(50);
  digitalWrite(LED, HIGH);
  delay(50);
}

// ===========================
// BUCLE PRINCIPAL
// ===========================
void loop() {
  //  Tomar foto
  camera_fb_t * fb = esp_camera_fb_get();
  if (!fb) return;

  for(int obj=0;obj<3;obj++){
    PX[obj] = 0;
    Dist[obj] = 0;
    xmax[obj] = 0;
    xmin[obj] = 160;
    }
  Centro = false;
  for (int i = 0; i < 160; i++) {
    histograma[i] = 0;
    histbool[i] = false;
  }
  //  Procesar imagen
  procesarImagen(fb->buf, fb->len);

  esp_camera_fb_return(fb); 

  //  Calcular y enviar al DevKit
  for(int obj=0;obj<3;obj++){
    if (PX[obj] != -1) {
      // --- Objeto visualizado ---
      Serial.print(PX[obj] - 80);
      Serial.print(",");
      if ((xmax[obj] - xmin[obj]) > 0) Serial.print(proporcion[obj]/(xmax[obj]-xmin[obj]));
      else Serial.print("X"); 
      Serial.print(",");
    } else {
      // --- Pelota perdida ---
      Serial.print("X"); 
      Serial.print(",");
      Serial.print("X"); 
      Serial.print(",");
    }
  }
  if (Suelo){
    Serial.print(Centro);
    Serial.print(",");
    if(ladoIzqOk) Serial.print(IZQ);
    else Serial.print("X");
    Serial.print(",");
    if(ladoDerOk) Serial.print(DER);
    else Serial.print("X");
    Serial.println();
  } else {
    Serial.print("X"); 
    Serial.print(",");
    Serial.print("X"); 
    Serial.print(",");
    Serial.print("X"); 
    Serial.println();
  }
}