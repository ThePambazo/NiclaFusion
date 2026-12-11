#include "Nicla_System.h"
#include "Arduino_BHY2.h"
#include <ArduinoBLE.h>

// Frecuencia de envío por BLE: 100 ms = 10 Hz (cambia a 50 para 20 Hz o 20 para 50 Hz)
#define QUAT_INTERVAL_MS 100

// Fusión de 6 ejes (Acelerómetro + Giroscopio) en el coprocesador BHI260AP
SensorQuaternion gameRot(SENSOR_ID_GAMERV);

// Servicio y característica BLE (mismos UUIDs de tu proyecto)
BLEService protectorService("2d0a0000-e0f7-5fc8-b50f-05e267afeb67");
BLEStringCharacteristic quatChar(
  "2d0a0001-e0f7-5fc8-b50f-05e267afeb67",
  BLERead | BLENotify,
  56
);

unsigned long lastQuatMs = 0;

void setup() {
  // Serial opcional para depuración por USB (SIN "while (!Serial);" para que arranque con batería)
  Serial.begin(115200);

  // Gestión de energía, carga de batería (100 mA al conectar USB) y LED RGB
  nicla::begin();
  nicla::leds.begin();
  nicla::enableCharging(100);

  // Iniciar coprocesador BHI260AP y habilitar únicamente el canal de cuaterniones 6-DoF
  BHY2.begin(NICLA_I2C);
  gameRot.begin();

  // Iniciar BLE
  if (!BLE.begin()) {
    // LED rojo fijo si falla la inicialización de BLE
    nicla::leds.setColor(255, 0, 0);
    while (1);
  }

  BLE.setLocalName("The_Protector");
  BLE.setAdvertisedService(protectorService);
  protectorService.addCharacteristic(quatChar);
  BLE.addService(protectorService);
  BLE.advertise();

  // Destello verde breve para confirmar que arrancó correctamente con batería
  nicla::leds.setColor(0, 60, 0);
  delay(300);
  nicla::leds.setColor(off);
}

void loop() {
  BLEDevice central = BLE.central();

  if (central) {
    // Azul tenue al conectarse (menor consumo de batería que brillo máximo)
    nicla::leds.setColor(0, 0, 40);

    while (central.connected()) {
      BHY2.update();
      unsigned long now = millis();

      if (now - lastQuatMs >= QUAT_INTERVAL_MS) {
        lastQuatMs = now;

        float w = gameRot.w();
        float x = gameRot.x();
        float y = gameRot.y();
        float z = gameRot.z();

        // Formato CSV compacto: "w,x,y,z" (aprox. 32 bytes, sin fragmentar memoria)
        char quatBuf[56];
        snprintf(quatBuf, sizeof(quatBuf), "%.4f,%.4f,%.4f,%.4f", w, x, y, z);
        quatChar.writeValue(quatBuf);
      }
    }

    // Apagar LED al desconectarse para ahorrar batería
    nicla::leds.setColor(off);
  }
}