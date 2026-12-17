
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BluetoothSerial.h>
#include <math.h>

Adafruit_MPU6050 mpu;
BluetoothSerial SerialBT;

// Pines de los sensores flex
const int pinIndice = 32;
const int pinMedio  = 33;
const int pinAnular = 34;

// Umbrales en milivoltios
const int umbralActivacion = 1000;
const int umbralDesactivacion = 1200;

// Estados de los dedos
bool indiceFlexionado = false;
bool medioFlexionado = false;
bool anularFlexionado = false;

// Variables del MPU6050
float anguloX = 0;
float anguloY = 0;
float anguloZ = 0;
float velocidadZ = 0;

float referenciaX = 0;
float referenciaY = 0;

float offsetGX = 0;
float offsetGY = 0;
float offsetGZ = 0;

const float alpha = 0.98;

// Control de tiempos
unsigned long tiempoAnterior = 0;
unsigned long ultimaLectura = 0;
unsigned long ultimoEnvio = 0;
unsigned long ultimoIntentoBT = 0;


// Leer un sensor flex
int leerSensor(int pin)
{
    long suma = 0;

    for (int i = 0; i < 5; i++)
    {
        suma += analogReadMilliVolts(pin);
    }

    return suma / 5;
}


// Detectar flexion con histeresis
bool detectarFlexion(int tension, bool estadoAnterior)
{
    if (tension <= umbralActivacion)
    {
        return true;
    }

    if (tension >= umbralDesactivacion)
    {
        return false;
    }

    return estadoAnterior;
}


// Calibrar giroscopio
void calibrarGiroscopio()
{
    sensors_event_t a, g, temp;

    const int muestras = 400;

    offsetGX = 0;
    offsetGY = 0;
    offsetGZ = 0;

    Serial.println("Calibrando MPU6050...");

    for (int i = 0; i < muestras; i++)
    {
        mpu.getEvent(&a, &g, &temp);

        offsetGX += g.gyro.x;
        offsetGY += g.gyro.y;
        offsetGZ += g.gyro.z;

        delay(5);
    }

    offsetGX /= muestras;
    offsetGY /= muestras;
    offsetGZ /= muestras;

    referenciaX = atan2(
        a.acceleration.y,
        a.acceleration.z) * 180.0 / PI;

    referenciaY = atan2(
        -a.acceleration.x,
        sqrt(a.acceleration.y * a.acceleration.y +
             a.acceleration.z * a.acceleration.z)
    ) * 180.0 / PI;

    anguloX = referenciaX;
    anguloY = referenciaY;
    anguloZ = 0;

    Serial.println("Calibracion terminada");
}


void setup()
{
    Serial.begin(115200);

    // Inicializar I2C y MPU6050
    Wire.begin(21, 22);

    if (!mpu.begin(0x68, &Wire))
    {
        Serial.println("No se encontro MPU6050");

        while (true)
        {
            delay(1000);
        }
    }

    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    calibrarGiroscopio();

    // Configurar entradas analogicas
    analogReadResolution(12);

    analogSetPinAttenuation(pinIndice, ADC_11db);
    analogSetPinAttenuation(pinMedio, ADC_11db);
    analogSetPinAttenuation(pinAnular, ADC_11db);

    // Bluetooth en modo maestro
    SerialBT.disableSSP();

    if (!SerialBT.begin("Guante_ESP32", true))
    {
        Serial.println("Error al iniciar Bluetooth");

        while (true)
        {
            delay(1000);
        }
    }

    SerialBT.setPin("1234", 4);

    tiempoAnterior = micros();
    ultimaLectura = millis();
    ultimoEnvio = millis();
    ultimoIntentoBT = millis() - 5000;

    Serial.println("Sistema iniciado");
}


void loop()
{
    // 1. Leer MPU6050 cada 20 ms
    if (millis() - ultimaLectura >= 20)
    {
        ultimaLectura = millis();

        sensors_event_t a, g, temp;
        mpu.getEvent(&a, &g, &temp);

        unsigned long ahora = micros();

        float dt = (ahora - tiempoAnterior) / 1000000.0;
        tiempoAnterior = ahora;

        if (dt <= 0 || dt > 0.1)
        {
            dt = 0.02;
        }

        // Angulos del acelerometro
        float accX = atan2(
            a.acceleration.y,
            a.acceleration.z) * 180.0 / PI;

        float accY = atan2(
            -a.acceleration.x,
            sqrt(a.acceleration.y * a.acceleration.y +
                 a.acceleration.z * a.acceleration.z)
        ) * 180.0 / PI;

        // Velocidades del giroscopio
        float gx = (g.gyro.x - offsetGX) * 180.0 / PI;
        float gy = (g.gyro.y - offsetGY) * 180.0 / PI;
        float gz = (g.gyro.z - offsetGZ) * 180.0 / PI;

        // Filtro complementario
        anguloX = alpha * (anguloX + gx * dt)
                + (1 - alpha) * accX;

        anguloY = alpha * (anguloY + gy * dt)
                + (1 - alpha) * accY;

        /* Velocidad de giro del eje Z */
        if (fabs(gz) < 0.5)
        {
            gz = 0;
        }

        velocidadZ = gz;

    }


    // 2. Leer sensores y enviar datos cada 100 ms
    if (millis() - ultimoEnvio >= 100)
    {
        ultimoEnvio = millis();

        int tensionIndice = leerSensor(pinIndice);
        int tensionMedio = leerSensor(pinMedio);
        int tensionAnular = leerSensor(pinAnular);

        indiceFlexionado = detectarFlexion(
            tensionIndice, indiceFlexionado);

        medioFlexionado = detectarFlexion(
            tensionMedio, medioFlexionado);

        
        /* Umbral individual del anular */
        if (tensionAnular <= 700)
            anularFlexionado = true;
        else if (tensionAnular >= 900)
            anularFlexionado = false;

        /* Datos del MPU6050 */
        float x = anguloX - referenciaX;
        float y = anguloY - referenciaY;
        float z = velocidadZ;

        // Trama completa
        char trama[90];

        snprintf(trama, sizeof(trama),
                 "M,%.1f,%.1f,%.1f,%d,%d,%d\r\n",
                 x, y, z,
                 indiceFlexionado ? 1 : 0,
                 medioFlexionado ? 1 : 0,
                 anularFlexionado ? 1 : 0);

        // Mostrar en monitor serie
        Serial.print(trama);

        // Enviar por Bluetooth
        if (SerialBT.connected())
        {
            SerialBT.print(trama);
        }
    }


    // 3. Reconectar Bluetooth si es necesario
    if (!SerialBT.connected() &&
        millis() - ultimoIntentoBT >= 5000)
    {
        ultimoIntentoBT = millis();

        Serial.println("Conectando con HC-06...");
        SerialBT.connect("HC-06");
    }


    // 4. Reiniciar referencia de angulos
    if (Serial.available())
    {
        char comando = Serial.read();

        if (comando == 'r' || comando == 'R')
        {
            referenciaX = anguloX;
            referenciaY = anguloY;
            anguloZ = 0;

            Serial.println("Referencia reiniciada");
        }
    }
}
