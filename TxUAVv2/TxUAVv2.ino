// ============================================================
// Xbox / BLE Gamepad Controller Library + nRF24L01 Link
// ============================================================
//
// DESCRIPTION:
// This project uses an external BLE Xbox controller library
// (e.g. BLEGamepadClient or equivalent) to read gamepad inputs
// on an ESP32 and transmits them via nRF24L01.
//
// ============================================================
// THIRD-PARTY DEPENDENCIES (IMPORTANT)
// ============================================================
//
// 1) BLE Gamepad Library
//    - This project uses a BLE controller wrapper (not developed here).
//    - Refer to its original repository for licensing and redistribution terms.
//    - Common licenses: MIT / Apache 2.0 (VERIFY before publishing).
//
// 2) RF24 Library (nRF24L01)
//    - External dependency for 2.4GHz wireless communication.
//    - Typically licensed under GPLv2 or similar (VERIFY exact version used).
//
// IMPORTANT:
// You MUST verify the license of each dependency before publishing
// this project publicly (GitHub, paper, commercial use, etc).
//
// ============================================================
// PROJECT OWNERSHIP
// ============================================================
//
// - This repository/project author only owns:
//   * Integration logic
//   * Control mapping
//   * Communication protocol design (controlPak / displayPak)
//
// - This project DOES NOT claim ownership of:
//   * BLE controller libraries
//   * RF24 / nRF24L01 driver code
//
// ============================================================
// LICENSE NOTE (PROJECT LEVEL)
// ============================================================
//
// Suggested license for THIS project:
// - MIT License (recommended for hardware + embedded projects)
// - OR Apache 2.0 if you want stronger patent protection
//
// BUT:
// Final license compatibility depends on RF24 + BLE library licenses.
//
// ============================================================

/*
      _=====_                               _=====_
     / _____ \                             / _____ \
   +.-'_____'-.---------------------------.-'_____'-.+
  /   |     |  '.                       .'  |  _  |   \
 / ___| /|\ |___ \                     / ___| /_\ |___ \
/ |      |      | ;  __           _   ; | _         _ | ;
| | <---   ---> | | |__|         |_:> | ||_|       (_)| |
| |___   |   ___| ;                   ; |___       ___| ;
|\    | \|/ |    /  _     ___      _   \    | (X) |    /|
| \   |_____|  .','" "', |___|  ,'" "', '.  |_____|  .' |
|  '-.______.-' /       \      /       \  '-._____.-'   |
|               |       |------|       |                |
|              /\       /      \       /\               |
|             /  '.___.'        '.___.'  \              |
|            /                            \             |
 \          /                              \           /
  \________/                                \_________/

Version 2 del programa, cambio en la forma de envio de datos atraves del nrf24l01
*/

//Configuracion del control de xbox
  #include <Arduino.h>
  #include <BLEGamepadClient.h>
  BLEController controller;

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

  RF24 radio(4, 5); // nRF24L01 (CE,CSN)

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


void setup() {
  Serial.begin(115200);
  SPI.begin();

//Setup Control
  controller.begin();

//Confirguracion del NRF25L01+, void setup
  radio.begin();
  radio.openWritingPipe(pipes[0]);
  radio.openReadingPipe(1, pipes[1]);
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


}

void loop() {
//Seccion de lectura del mando 
  if (controller.isConnected()){  //Meterle un sistema de seguirdad mas adelante
    // Guardar valores recibidos de los botones del control
    controlPak.ControlStatus = 1;
    BLEControlsEvent e;
    controller.readControls(e);
    controlPak.LT              = (e.leftTrigger*100); 
    controlPak.RT              = (e.rightTrigger*100);
    controlPak.JLx             = ((e.leftStickX + 1)*100);
    controlPak.JLy             = ((e.leftStickY + 1)*100);
    controlPak.JRx             = ((e.rightStickX + 1)*100);
    controlPak.JRy             = ((e.rightStickY + 1)*100);

    controlPak.Bot_A           = e.buttonA;
    controlPak.Bot_B           = e.buttonB;
    controlPak.Bot_X           = e.buttonX;
    controlPak.Bot_Y           = e.buttonY;

    controlPak.LB              = e.leftBumper;
    controlPak.RB              = e.rightBumper;

    controlPak.DPad_Up         = e.dpadUp;
    controlPak.DPad_Down       = e.dpadDown;
    controlPak.DPad_Left       = e.dpadLeft;
    controlPak.DPad_Right      = e.dpadRight;

    controlPak.Start           = e.menu;
    controlPak.Back            = e.view;
    controlPak.LeftStick_Click = e.leftStickButton;
    controlPak.RightStick_Click= e.rightStickButton;
    controlPak.Home            = e.xbox;
    //Serial.println(controlPak.LT);
  }else {
    //Serial.println("controller not connected");
  }
  // Imprimir en el serial los datos de entrada
  if(false){ 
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

//Seccion de envio y recepcion de datos
  unsigned long loop_start = millis();
  radio.stopListening();

  if (!radio.write( &controlPak, sizeof(controlPak) )) {
    // Serial.println(F("failed."));
    }
  radio.startListening();

  //"Trabar" el programa hasta que halla algo en la recepcion del modulo
  while ( !radio.available() && (millis() - loop_start) < 200) { 
    // Serial.println(F("waiting."));
  }

  //Mensaje de error por si tarda mas del 200 milisegundos en que llegue un mensaje
  if (millis() - loop_start >= 200) {
    //printf("Failed. Timeout: %i...", millis() - loop_start);
    _fail++;
  }else{  //Lectura del mensaje y guardarlo en la estructura displayPak
    // get the telemetry data
    radio.read( &displayPak, sizeof(displayPak) );
    // Serial.print("Got response ");
    _success++;
  }
  //Comparativa de la llegada y transmision de datos
   if (_fail + _success >= COUNT)
    {
      int _ratio = 100 * _fail / (_fail + _success);
      Serial.print("Time ");
      _startTime = (millis() - _startTime);
      Serial.print(_startTime);
      Serial.print(" success ");
      Serial.print(_success);
      Serial.print(" timeout ");
      Serial.print(_fail);
      Serial.print(" Failed ");
      Serial.print(_ratio);
      Serial.print("% ");
      for (int _i = 0; _i < _ratio; _i++) Serial.print("*");
      Serial.print(" red ");
      Serial.print(displayPak.red);
      Serial.print(" green ");
      Serial.print(displayPak.green);
      Serial.print(" blue ");
      Serial.print(displayPak.blue);
      Serial.println();
      _success = 0;
      _fail = 0;
      _startTime = millis();
    }

}
