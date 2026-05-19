/*******************************************************************************************
 * PROJECT: Experimental UAV / Remote Control System (ESP32 + NRF24L01+)
 *
 * VERSION: 2
 * DESCRIPTION:
 * This program implements a wireless control system using an ESP32 and NRF24L01+ module.
 * It receives control data (joysticks, buttons, triggers) from a transmitter node and
 * drives actuators such as servos and PWM-controlled thrusters. It also sends back
 * telemetry/display data.
 *
 * HARDWARE:
 * - ESP32
 * - NRF24L01+ RF transceiver module
 * - Servo actuators (ailerons, elevator, rudder)
 * - PWM motor/thruster control
 *
 * FEATURES:
 * - RF communication using Nordic nRF24L01+ (RF24 library)
 * - Bidirectional data exchange (control input + telemetry output)
 * - Servo-based flight surface control
 * - PWM thruster power ramping
 *
 * IMPORTANT NOTES:
 * - This is an experimental control system intended for educational and prototyping use only.
 * - Timing, reliability, and safety mechanisms are NOT production-grade.
 * - RF communication is subject to packet loss and latency.
 * - Struct-based RF transmission assumes identical memory layout on both nodes.
 *
 * SAFETY WARNING:
 * This code controls physical actuators and motors. Improper use may cause:
 * - Mechanical damage
 * - Electrical damage
 * - Injury or unsafe operation
 *
 * Use at your own risk.
 *
 * LICENSING:
 * This project uses the RF24 library by TMRh20, which is licensed under GNU GPL v2.
 * Therefore, this project is distributed under a GPL-compatible license.
 *
 * RF24 Library:
 * https://github.com/nRF24/RF24
 *
 * RECOMMENDED LICENSE:
 * GNU General Public License v2.0 or later (GPL-2.0-or-later)
 *
 * DISCLAIMER:
 * The author is not responsible for any damage or misuse resulting from the use of this code.
 *
 *******************************************************************************************/

/*
                                /||\                                           
                               / -- \                                          
                              /      \                                         
                              |  ::  |                                         
                              |  __  |                                         
                              | /  \ |                                         
    ____________________ _|_  | |  | |  _|_ ____________________               
   /--------------------|   |----------|   |--------------------\              
   |                    |   |          |   |                    |              
   |     :              |   |    ::    |   |            :       |              
   |_______________ ___ \   /          \   / ___ _______________|              
    \______________|___|______________| |__|___|_____________/               
                         | |  |  ||  |  | |                                    
                              |  ||  |
                              |      |
                              |      |                                         
                              |      |                                                                                  
                          ____|  ||  |____                                     
                         / :    \||/    : \                                    
                         | ____  ||  ____ | -ced                               
                          \___|__||__|___/                                     
                                 ||                                            

Version 2 del programa, cambio en la forma de envio de datos atraves del nrf24l01
*/
//Confirguracion del NRF25L01
  #include <SPI.h>
  #include <RF24.h>
  #include <printf.h>

  #define COUNT 10 // nomber for statistics

  #define DATARATE RF24_250KBPS
  //  #define DATARATE RF24_1MBPS
  // #define DATARATE RF24_250KBPS

  // Radio pipe addresses for the 2 nodes to communicate.
  const uint64_t pipes[2] = {0xF0F0F0F0E1LL, 0xF0F0F0F0D2LL};

  RF24 radio(16, 17); // nRF24L01 (CE,CSN)

  //Tiene que ver con el status de la recepcion de datos
  int _success = 0;
  int _fail = 0;
  unsigned long _startTime = 0;
  //Estructura del envio de datos, en este caso, los botones del control
  typedef struct{
    uint8_t ControlStatus;  //Status del control
    uint8_t LT, RT, JLx, JLy, JRx, JRy;                 // Triggers y sticks (pueden ser negativos)
    uint8_t Bot_A, Bot_B, Bot_X, Bot_Y;                 // Botones binarios
    bool LB, RB;                                        // Bumpers
    bool DPad_Up, DPad_Down, DPad_Left, DPad_Right;     // D-Pad
    bool Start, Back, LeftStick_Click, RightStick_Click, Home;} // Otros botones
  controlDef;
  controlDef controlPak;
  //Estructura de los datos para mostrar en la pantalla oled, nota: cambiarlos con los datos de los sensores del UAV
  typedef struct{
    float red;
    float green;
    float blue;}
  displayDef;
  displayDef displayPak;
  //variables para la cordinacion y recepcion de datos
  uint8_t ReceptionSteps = 1;
  unsigned long wait_for_ready_start = 0;
//


//Configuracion de actuadores
  //Configuracion de los motores
    #define PWM_Frecuencia1                5000 // Frecuencia del pwm en Hz 
    #define PWM_Canal_1                       2    // Canal del pwm
    #define PWM_bit_1                         8    // Resolucion del pwm
    //Configuracion de senal de motores
      const int ledChannel = 15;    // Canal PWM, puede ser de 0 a 15
      const int RightThrusterPin = 2;        // Pin al que está conectado el dispositivo
      const int frequency = 5000;  // Frecuencia en Hz
      const int resolution = 8;    // Resolución en bits (de 1 a 15)
      //Potencia de motores, ambos de 0 a 255
      uint8_t ThrustersPotency = 0; //Thrusters potency 0 - 255
      uint8_t RightThrusterPWM = 0;
      uint8_t LeftThrusterPWM = 0;  
      //Controlador de flujo de potencia por tiempo de boton presionado
      unsigned long startMillis;  
  //Configuracion de los servos
  #include <ESP32Servo.h>
  Servo LeftAileronServo;  //Crea un objeto tipo servo para el aleron izquerdo
  Servo RightAileronServo; //Crea un objeto tipo servo para el aleron derecho
  Servo ElevatorServo;     //Crea un objeto tipo servo para el elevador
  Servo RudderServo;       //Crea un objeto tipo servo para el timon
  //Servo pins
  uint8_t LeftAileronSPin   = 33;
  uint8_t RightAileronSPin  = 14;
  uint8_t ElevatorSPin      = 27;
  uint8_t RudderSPin        = 26;

  uint8_t LeftAileronAngle  = 90;
  uint8_t RightAileronAngle = 90;
  uint8_t ElevatorAngle     = 90;
  uint8_t RudderAngle       = 90;
//


//Declaracion de funciones
  void PrintInSerialControlPakVariables(bool PrintData);
  void UpdateActuatorsState();
  void UpdateAircraftSensorsDataToDisplayPak();
//

void setup() {
  Serial.begin(115200);
  SPI.begin();

//Configuracion del NRF24l01+, void setup
  radio.begin();
  radio.openWritingPipe(pipes[1]);
  radio.openReadingPipe(1, pipes[0]);
  radio.setDataRate( DATARATE ) ;
  radio.setPALevel( RF24_PA_MAX ) ;
  radio.setChannel(0x3); // antes era 0x34
  radio.enableDynamicPayloads() ;
  radio.enableAckPayload();               // not used here
  radio.setRetries(0, 15);                // Smallest time between retries, max no. of retries
  radio.setAutoAck( true ) ;

  radio.printDetails();                   // Dump the configuration of the rf unit for debugging

  radio.powerUp();
  radio.startListening();


//Inicializacion de los actuadores que no son servos
  ledcAttachChannel(RightThrusterPin, frequency, resolution, ledChannel); 
  
//Inicializacion de los servos
  ESP32PWM::allocateTimer(0);
	ESP32PWM::allocateTimer(1);
	ESP32PWM::allocateTimer(2);
	ESP32PWM::allocateTimer(3);
	LeftAileronServo.setPeriodHertz(50);    // standard 50 hz servo
	LeftAileronServo.attach(LeftAileronSPin, 500, 2400); // attaches the servo on pin to the servo object
  RightAileronServo.setPeriodHertz(50);    // standard 50 hz servo
	RightAileronServo.attach(RightAileronSPin, 500, 2400); // attaches the servo on pin to the servo object

  ElevatorServo.setPeriodHertz(50);    // standard 50 hz servo
	ElevatorServo.attach(ElevatorSPin, 500, 2400); // attaches the servo on pin to the servo object
  
  RudderServo.setPeriodHertz(50);    // standard 50 hz servo
	RudderServo.attach(RudderSPin, 500, 2400); // attaches the servo on pin to the servo object

}

void loop() {
/*
//Recepcion y envio de datos
  if(radio.available()){
    switch (ReceptionSteps){
      case 1:
        radio.read(&controlPak, sizeof(controlPak));
        UpdateAircraftSensorsDataToDisplayPak();
        // Keep listening in case of transmitter is retransmitting the message
        // The delay should be enough to cover all the possible retries
        wait_for_ready_start = millis();
        ReceptionSteps = 2;
        Serial.println("Radio data was read...");
        radio.startListening();
      break;

      case 2:
        if (radio.available()){
          controlDef dataDummy;
          // Get (and discard) the answer data
          radio.read(&dataDummy, sizeof(dataDummy));}
        
        if ((millis() - wait_for_ready_start) > 100){
          ReceptionSteps = 3;
          Serial.println("data dummy was read...");}
      break;

      case 3:
        // Send the final one back. This way, we don't delay
        // the reply while we wait on serial i/o.
        radio.stopListening();
        radio.write( &displayPak, sizeof(displayPak) );
        //Serial.print("Sent response ");
        // Now, resume listening so we catch the next packets.
        radio.startListening();
        ReceptionSteps = 1;
        Serial.println("data was sended");
      break;
    }
  }*/
//


//Antiguo formato de envio y recepcion
  // if there is data ready
  if (radio.available()){

    radio.read(&controlPak, sizeof(controlPak));

    UpdateAircraftSensorsDataToDisplayPak();

    // Keep listening in case of transmitter is retransmitting the message
    // The delay should be enough to cover all the possible retries
    unsigned long wait_for_ready_start = millis();
    while ((millis() - wait_for_ready_start) < 100)
    {UpdateActuatorsState();
      if (radio.available())
      {
        controlDef dataDummy;
        // Get (and discard) the answer data
        radio.read(&dataDummy, sizeof(dataDummy));
      }
    }

    // Send the final one back. This way, we don't delay
    // the reply while we wait on serial i/o.
    radio.stopListening();
    radio.write( &displayPak, sizeof(displayPak) );
    //Serial.print("Sent response ");

    // Now, resume listening so we catch the next packets.
    radio.startListening();
  }
//

//imprimir datos leeidos por el modulo en el serial
  //PrintInSerialControlPakVariables(true);

//Acciones con los datos de entrada
  UpdateActuatorsState();
}

void PrintInSerialControlPakVariables(bool PrintData){
  // Imprimir en el serial los datos de entrada
  if(PrintData){ 
    Serial.println(
    "0-ControlStatus: " + String(controlPak.ControlStatus) + " | " +
    "1-LT: " + String(controlPak.LT) + " | " +
    "2-RT: " + String(controlPak.RT) + " | " +
    "3-JLx: " + String(controlPak.JLx) + " | " +
    "4-JLy: " + String(controlPak.JLy) + " | " +
    "5-JRx: " + String(controlPak.JRx) + " | " +
    "6-JRy: " + String(controlPak.JRy) + " | " +
    "7-Bot_A: " + String(controlPak.Bot_A) + " | " +
    "8-Bot_B: " + String(controlPak.Bot_B) + " | " +
    "9-Bot_X: " + String(controlPak.Bot_X) + " | " +
    "10-Bot_Y: " + String(controlPak.Bot_Y) + " | " +
    "11-LB: " + String(controlPak.LB) + " | " +
    "12-RB: " + String(controlPak.RB) + " | " +
    "13-DPad_Up: " + String(controlPak.DPad_Up) + " | " +
    "14-DPad_Down: " + String(controlPak.DPad_Down) + " | " +
    "15-DPad_Left: " + String(controlPak.DPad_Left) + " | " +
    "16-DPad_Right: " + String(controlPak.DPad_Right) + " | " +
    "17-Start: " + String(controlPak.Start) + " | " +
    "18-Back: " + String(controlPak.Back) + " | " +
    "19-LeftStick_Click: " + String(controlPak.LeftStick_Click) + " | " +
    "20-RightStick_Click: " + String(controlPak.RightStick_Click) + " | " +
    "21-Home: " + String(controlPak.Home)
    );}
}

void UpdateActuatorsState(){
  LeftAileronAngle = map(controlPak.JLx, 0, 200, 110, 70);
  LeftAileronServo.write(LeftAileronAngle); 
  RightAileronAngle = map(controlPak.JLx, 0, 200, 110, 70);
  RightAileronServo.write(RightAileronAngle);

  ElevatorAngle = map(controlPak.JLy, 0, 200, 130, 50);
  ElevatorServo.write(ElevatorAngle);

  RudderAngle = map((controlPak.LT - controlPak.RT + 100), 0, 200, 70, 110);
  RudderServo.write(RudderAngle);

  if (millis() - startMillis >= 15){
    startMillis = millis();
    if(controlPak.Bot_A && ThrustersPotency < 255){
      ThrustersPotency++;
    }
    if(controlPak.Bot_B && ThrustersPotency > 0){
      ThrustersPotency--;
    }
    RightThrusterPWM = ThrustersPotency;
    LeftThrusterPWM = ThrustersPotency;
    Serial.println(ThrustersPotency);
  }
  ledcWrite(RightThrusterPin, RightThrusterPWM);
}

void UpdateAircraftSensorsDataToDisplayPak(){
  displayPak.red = 123;
  displayPak.green = 123;
  displayPak.blue = 123;

}
