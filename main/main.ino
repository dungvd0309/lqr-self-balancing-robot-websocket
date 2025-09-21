#include <Wire.h>
#include <Kalman.h>
#include <MPU6050.h>

#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

#include "webhandler.h"

#define DEG_TO_RAD PI/180

// Các chân mạch cầu H
#define ENA 32
#define IN1 33
#define IN2 25
#define IN3 26
#define IN4 27
#define ENB 14

// Các chân encoder (2 chân left và 2 chân right)
#define S1L 19
#define S2L 18
#define S1R 17
#define S2R 16 

#define PWM_FREQ 20000      // Tần số PWM
#define MIN_PWM 140         // PWM bé nhất motor có thể chạy

// Đèn báo trạng thái robot
//(Nháy nhanh: Không kết nối được với MPU6050 | Nháy chậm: chờ kết nối Wifi | Sáng: đã kết nối Wifi)
#define LED LED_BUILTIN
bool ledState = 0;

#define factortheta PI/100    //Giá trị thay đổi của điểm đặt theta mỗi 7ms khi điều khiển
#define factorphi PI/200     //Giá trị thay đổi của điểm đặt phi mỗi 7ms khi điều khiển


// Setup Wifi
const char* ssid = "DungVD";
const char* password = "123456789";
// Đặt IP tĩnh
IPAddress staticIP(192, 168, 122, 64);
IPAddress gateway(192, 168, 122, 233);
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(192, 168, 122, 233); 
IPAddress secondaryDNS(0, 0, 0, 0);  
// Khởi tạo Webserver + Websocket
WebServer server(80);
WebSocketsServer webSocket = WebSocketsServer(81);
String JSONtxt;                           // String JSON truyền message thông qua Websocket
String direction="stop";                  // Hướng điều khiển: up, down, left, right, stop


// Dữ liệu động cơ //
volatile long leftCount = 0;               // đếm xung encoder trái
volatile long rightCount = 0;              // đếm xung encoder phải
unsigned long timerloop = 0;
// Dữ liệu MPU6050 //
MPU6050 mpu6050;
Kalman kalman;
int16_t ax, ay, az, gx, gy, gz;            // accel và gyro theo trục x, y, z
float accAngle, gyroAngle, currentAngle;   // góc quay tính theo accelerator, gyroscope va sensor fusion cua MPU6050
float gyro;                                // vận tốc góc quay của robot
unsigned long timer = 0;                         


//////////////////////////////////////////
//                  LQR                 //
//////////////////////////////////////////
long PWML, PWMR; //PWM output for H-Brigde
float K1, K2, K3, K4, K5, K6; // Các hệ số ma trận K

float theta, psi, phi;
float thetadot, psidot, phidot;
float thetaold = 0, psiold = 0, phiold = 0;

float leftvolt; //output động cơ trái của LQR
float righvolt; //output động cơ phải của LQR

float addtheta;// lưu điểm đặt theta
float addphi;  // lưu điểm đặt phi
//////////////////////////////////////////


//////////////////////////////////////////
//        MOTOR CONTROLLER CLASS        //
//////////////////////////////////////////
//Tao lop MotorController dieu khien dong co
class MotorController {
  protected: 
    uint8_t _enL, _in1, _in2, _enR, _in3, _in4;
  public:
    MotorController(int enL, int in1, int in2, int enR, int in3, int in4) 
    {
      _enL = enL;
      _in1 = in1;
      _in2 = in2;
      _enR = enR;
      _in3 = in3;
      _in4 = in4;
    }
    // Phương thức khai báo các chân động cơ
    void init() {
      pinMode(_in1, OUTPUT);
      pinMode(_in2, OUTPUT);
      pinMode(_in3, OUTPUT);
      pinMode(_in4, OUTPUT);

      digitalWrite(_in1, LOW); digitalWrite(_in2, LOW);
      digitalWrite(_in3, LOW); digitalWrite(_in4, LOW);  
    }

    // Các phương thức di chuyển
    // void movePWM(int leftPWM, int rightPWM) 
    // {
    //   digitalWrite(_in1, leftPWM < 0 ? HIGH : LOW);
    //   digitalWrite(_in2, leftPWM < 0 ? LOW : HIGH);
    //   digitalWrite(_in3, rightPWM < 0 ? HIGH : LOW);
    //   digitalWrite(_in4, rightPWM < 0 ? LOW : HIGH);
    //   analogWrite(_enL, abs(leftPWM));
    //   analogWrite(_enR, abs(rightPWM));
    // }
    void movePWM(int leftPWM, int rightPWM, int minPWM)
    {
      // Loại bỏ xung khiến động cơ không chạy được
      int realLeftPWM = (leftPWM == 0) ? 0 : map(abs(leftPWM), 0, 255, minPWM, 255);
      int realRightPWM = (rightPWM == 0) ? 0 : map(abs(rightPWM), 0, 255, minPWM, 255);
      digitalWrite(_in1, leftPWM < 0 ? HIGH : LOW);
      digitalWrite(_in2, leftPWM < 0 ? LOW : HIGH);
      digitalWrite(_in3, rightPWM < 0 ? HIGH : LOW);
      digitalWrite(_in4, rightPWM < 0 ? LOW : HIGH);
      analogWrite(_enL, realLeftPWM);
      analogWrite(_enR, realRightPWM);            
    }
    void reset() {
      leftCount = 0; rightCount = 0;
      theta = 0; thetaold = 0; thetadot = 0;
      phi = 0; phiold = 0; phidot = 0;
      addtheta = 0; addphi = 0;
    }
    void stopandreset() 
    {
      digitalWrite(_in1, LOW);
      digitalWrite(_in2, LOW);
      digitalWrite(_in3, LOW);
      digitalWrite(_in4, LOW);
      analogWrite(_enL, 0);
      analogWrite(_enR, 0);
      this->reset();
    }
};
// Tạo đối tượng lớp MotorController
MotorController motors(ENA, IN1, IN2, ENB, IN3, IN4);
//////////////////////////////////////////


//////////////////////////////////////////
//        CAC HAM PHUC VU NGAT          //
//////////////////////////////////////////
// Ngắt ngoài: đếm xung encoder
void IRAM_ATTR updateLeft() 
{
  if (digitalRead(S2L) == HIGH) {
    leftCount++;
  } else {
    leftCount--;
  }
}
void IRAM_ATTR updateRight() 
{
  if (digitalRead(S2R) == HIGH) {
    rightCount--;
  } else {
    rightCount++;
  }
}
//////////////////////////////////////////
//Tạo task để chạy trên core 0 của ESP32
TaskHandle_t Task1;

//////////////////////////////////////////
//                SETUP                 //
//////////////////////////////////////////
void setup() 
{
  Serial.begin(115200); 
  Wire.begin(); // Giao tiếp I2C cho MPU6050
  delay(1000);

  //Khởi tạo I/O các chân
  motors.init();              // chân điều khiển động cơ
  pinMode(S1L, INPUT_PULLUP); // chân encoder
  pinMode(S2L, INPUT_PULLUP);
  pinMode(S1R, INPUT_PULLUP);
  pinMode(S2R, INPUT_PULLUP);
  pinMode(LED, OUTPUT);

  // Đặt tần số PWM cao để giảm tiếng động cơ
  ledcAttach(ENA, PWM_FREQ, 8);    // ledcAttach(pin, freq, resolution)
  ledcAttach(ENB, PWM_FREQ, 8);

  // Khởi tạo ngắt ngoài cho 2 chân đếm xung
  attachInterrupt(S1L, updateLeft, RISING);
  attachInterrupt(S1R, updateRight, RISING);

  // Tạo task cho core 0 của ESP32 (ESP32 dual core mặc định chạy code ở core 1)
  xTaskCreatePinnedToCore(
                    Core0code,   /* Task function. */
                    "Core0",     /* name of task. */
                    10000,       /* Stack size of task */
                    NULL,        /* parameter of the task */
                    1,           /* priority of the task */
                    &Task1,      /* Task handle to keep track of created task */
                    0);          /* pin task to core 0 */     
  delay(500); 

  // Setup MPU6050 
  mpu6050.initialize(); 
  Serial.println(F("Testing MPU6050 connection..."));
  // Báo lỗi kết nối MPU6050
  if(mpu6050.testConnection() == false){
    Serial.println("MPU6050 connection failed");
    // Đèn nháy báo lỗi 
    while(true){
      ledState = !ledState;
      digitalWrite(LED, ledState);
      delay(50);
    }
  }
  else {
    Serial.println("MPU6050 connection successful");
  }

  //Hiệu chuẩn MPU6050
  mpu6050.setXGyroOffset(97);
  mpu6050.setYGyroOffset(-47);
  mpu6050.setZGyroOffset(-13);
  mpu6050.setXAccelOffset(-4462);
  mpu6050.setYAccelOffset(-857);
  mpu6050.setZAccelOffset(754);

  // Đặt góc ban đầu theo accel
  mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  currentAngle = atan2(-ax, az) * RAD_TO_DEG; 

  // Setup Kalman filter cho góc
  kalman.setAngle(currentAngle);
  kalman.setQangle(0.0000085);
  kalman.setQbias(0.000005);
  kalman.setRmeasure(0.0009);

  // Setup LQR
  K1 = 12;    //k1*theta - góc tới
  K2 = 11;    //k2*thetadot - vận tốc di chuyển tới
  K3 = 300;   //k3*psi - góc nghiêng
  K4 = 14;    //k4*psidot - vận tốc góc nghiêng
  K5 = 15;    //k5*phi  - góc quay
  K6 = 2;     //k6*phidot - vận tốc góc quay
  addphi = 0;
  addtheta = 0;

  // Dat thoi gian ban dau
  timer = micros();

  delay(2);
}
//////////////////////////////////////////

//////////////////////////////////////////
//             CORE 0 CODE              //
//////////////////////////////////////////
void Core0code(void * pvParameters){
  //        SETUP CORE0        //
  pinMode(LED, OUTPUT);
  WiFi.begin(ssid, password);
  //Đèn nháy đợi kết nối Wifi
  while(WiFi.status() != WL_CONNECTED){
    ledState = !ledState;
    digitalWrite(LED, ledState);
    Serial.println("."); 
    delay(500);
  }
  //Set IP tĩnh
  if(!WiFi.config(staticIP, gateway, subnet, primaryDNS, secondaryDNS)) {
    Serial.println("Failed to configure Static IP");
  } else {
    Serial.println("Static IP configured!");
  }
  //Đặt Wifi ở chế độ station
  WiFi.mode(WIFI_STA);
  Serial.println();
  Serial.print("Local IP: ");
  Serial.println(WiFi.localIP());
  
  //Bật WebServer + WebSocket
  server.on("/", webHandle);
  server.begin(); webSocket.begin();
  webSocket.onEvent(webSocketEvent);
  ledState = true;
  digitalWrite(LED, ledState);
  ////////////////////////////////
  
  while(1) {
    //Loop Websocket + xử lý thông tin từ Client
    webSocket.loop(); server.handleClient();
    //Gửi góc hiện tại thông qua JSON
    JSONtxt = "{\"angle\":\"" + String(currentAngle,2) + "\"}";
    webSocket.broadcastTXT(JSONtxt);
    delay(1);
  }
}
//////////////////////////////////////////

//////////////////////////////////////////
//              MAIN LOOP               //
//////////////////////////////////////////
void loop() 
{
  getAngle();
  if ((micros() - timerloop) > 6000) {
    // Tính các góc theta, psi, phi
    theta = gettheta(leftCount, rightCount) * DEG_TO_RAD;
    psi = currentAngle * DEG_TO_RAD;
    phi = getphi(leftCount, rightCount) * DEG_TO_RAD;
    
    // Tính deltaT và đặt thời gian cũ
    float dt = (float)((micros() - timerloop)) / 1000000.0;
    timerloop = micros();

    // Tính vận tốc các góc theta, psi, phi
    thetadot = (theta - thetaold) / dt;
    psidot = gyro * DEG_TO_RAD;
    phidot = (phi - phiold) / dt;

    thetaold = theta;
    // psiold = psi;
    phiold = phi;

    controlEvent();
    getlqr(theta + addtheta, thetadot, psi, psidot, phi + addphi, phidot);

    if(abs(currentAngle) > 30) {
      // Dừng và reset các thông số góc khi góc nghiêng robot > 30
      motors.stopandreset();
    } else {
      motors.movePWM(PWML,PWMR,MIN_PWM);
    }
  }
}
//////////////////////////////////////////

// Hàm tính toán góc nghiêng robot
void getAngle() 
{
  //Lấy dữ liệu từ MPU6050
  mpu6050.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  
  accAngle = atan2(-ax, az) * RAD_TO_DEG;                       // góc nội suy theo accelerator
  gyro = gy/131.0;                                              // vận tốc góc - MPU6050 gyro co 131 LSB(°/sec) o che do ±250   

  unsigned long currentTime = micros();
  float deltaT = (float)(currentTime - timer) / 1000000.0;    // tính khoảng thời gian tới lần đo cuối cùng
  timer = currentTime;

  // // Complementary Filter (Bo loc bo sung)
  // gyroAngle = currentAngle + (gyro * deltaT);                // góc tính theo gyro
  // currentAngle = 0.9934 * gyroAngle + 0.0066 * accAngle;        

  // Kalman Filter
  currentAngle = kalman.getAngle(accAngle, gyro, deltaT);        
}

// Hàm tính góc tới robot
float gettheta(long lencoder, long rencoder) 
{
  float angle = 0.5 * (360 / 223) *  (lencoder + rencoder); // 224: số xung 1 vòng của encoder
  return angle;
}

// Hàm tính góc đánh lái robot
float getphi(long lencoder, long rencoder) 
{
  float angle = (3.5 / 15.5) * (360 / 223) * (lencoder - rencoder); // 3.5: bán kính bánh xe; 16: 2*khoảng cách 2 bánh xe
  return angle;
}

// Hàm LQR
void getlqr(float theta_, float thetadot_, float psi_, float psidot_, float phi_, float phidot_) 
{
  leftvolt = K1 * theta_ + K2 * thetadot_ + K3 * psi_ + K4 * psidot_ - K5 * phi_ - K6 * phidot_;
  righvolt = K1 * theta_ + K2 * thetadot_ + K3 * psi_ + K4 * psidot_ + K5 * phi_ + K6 * phidot_;
  PWML = map(leftvolt, -(K3 * PI) / 15, K3 * PI / 15, -250, 250); //Limit 15 deg.
  PWMR = map(righvolt, -(K3 * PI) / 15, K3 * PI / 15, -250, 250);

  PWML = constrain(PWML, -240, 240);
  PWMR = constrain(PWMR, -240, 240);
}

// Hàm điều khiển di chuyển Robot
void controlEvent() {
  // Thêm factor vào điểm đặt mỗi 7ms
  if (direction == "up" ) 
    addtheta = addtheta + factortheta;
  else if(direction == "down") 
    addtheta = addtheta - factortheta;
  else if(direction == "left")
    addphi = addphi + factorphi;
  else if(direction == "right") 
    addphi = addphi - factorphi;
}


// Ham thay doi LQR bang Serial (dùng dể test)
// void changeLQRSerial() 
// {
//   if (Serial.available() > 0) 
//   {
//     // Read the incoming data as a string
//     String inputString = Serial.readStringUntil('\n');
    
//     // Find the indices of the spaces
//     int space1 = inputString.indexOf(' ');
//     int space2 = inputString.indexOf(' ', space1 + 1);
//     int space3 = inputString.indexOf(' ', space2 + 1);
//     int space4 = inputString.indexOf(' ', space3 + 1);
//     int space5 = inputString.indexOf(' ', space4);
    
//     // Ensure all spaces are found
//     if (space1 > 0 && space2 > 0 && space3 > 0 && space4 > 0 && space5 > 0) 
//     {
//       // Extract six floating-point numbers from the string
//       K1 = inputString.substring(0, space1).toFloat();
//       K2 = inputString.substring(space1 + 1, space2).toFloat();
//       K3 = inputString.substring(space2 + 1, space3).toFloat();
//       K4 = inputString.substring(space3 + 1, space4).toFloat();
//       K5 = inputString.substring(space4 + 1, space5).toFloat();
//       K6 = inputString.substring(space5 + 1).toFloat();
//     }
//   }
// }




