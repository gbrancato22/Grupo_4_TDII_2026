/*
 * control_brazo.c
 *
 *  Created on: 10 dic 2026
 *      Author: Gabriel Brancato / Maximo Altamiranda / Tomas Gandur
 */

#include "control_brazo.h"
#include "servo_STM32.h"
#include <stdlib.h>

/* Parametros de control */

// Tiempos
#define PERIODO_CONTROL_MS       50
#define TIEMPO_SIN_DATOS_MS     500

// Inclinacion de la mano
#define UMBRAL_INCLINACION       20
#define UMBRAL_RAPIDO_XY         40
#define MARGEN_EJES               8

// Control del eje Z
#define MARGEN_INCLINACION_Z     30   	/*sensibilidad del eje z*/
#define UMBRAL_Z_LENTO           25
#define UMBRAL_Z_RAPIDO          60

// Velocidad de los servomotores
#define PASO_BASE                 1
#define PASO_HOMBRO               1
#define PASO_CODO_LENTO           1
#define PASO_CODO_RAPIDO          2
#define PASO_Z_LENTO              2
#define PASO_Z_RAPIDO             3

// Posiciones de la pinza
#define PINZA_CERRADA          60.0f
#define PINZA_ABIERTA         170.0f


/* Servomotores */
static Servo_t servoBase;
static Servo_t servoHombro;
static Servo_t servoCodo;
static Servo_t servoMuñeca;
static Servo_t servoPinza;

/* Posiciones iniciales */
static int posicionBase = 90;
static int posicionHombro = 180;
static int posicionCodo = 180;
static int posicionMuñeca = 0;

/* Tiempo del ultimo control */
static uint32_t ultimoControl = 0;


/* Limitar el recorrido de un servomotor */
static int LimitarAngulo(int angulo, int minimo, int maximo)
{
    if (angulo < minimo)
        return minimo;

    if (angulo > maximo)
        return maximo;

    return angulo;
}


/* Calcular el paso segun la inclinacion */
static int CalcularPaso(int angulo)
{
    if (angulo > UMBRAL_RAPIDO_XY)
        return PASO_CODO_RAPIDO;

    if (angulo > UMBRAL_INCLINACION)
        return PASO_CODO_LENTO;

    if (angulo < -UMBRAL_RAPIDO_XY)
        return -PASO_CODO_RAPIDO;

    if (angulo < -UMBRAL_INCLINACION)
        return -PASO_CODO_LENTO;

    return 0;
}


/* Inicializar los cinco servomotores */
void ControlBrazo_Init(TIM_HandleTypeDef *htim1,
                      TIM_HandleTypeDef *htim4)
{
    SERVO_InitAt(&servoBase, htim1,
                 TIM_CHANNEL_1, 500, 2500, 90.0f);

    SERVO_InitAt(&servoHombro, htim1,
                 TIM_CHANNEL_2, 500, 2500, 180.0f);

    SERVO_InitAt(&servoCodo, htim1,
                 TIM_CHANNEL_3, 500, 2500, 180.0f);

    SERVO_InitAt(&servoMuñeca, htim4,
                 TIM_CHANNEL_3, 650, 2350, 0.0f);

    SERVO_InitAt(&servoPinza, htim4,
                 TIM_CHANNEL_4, 600, 2350, 90.0f);

    SERVO_SetLimits(&servoBase, 0.0f, 180.0f);
    SERVO_SetLimits(&servoHombro, 0.0f, 180.0f);
    SERVO_SetLimits(&servoCodo, 0.0f, 180.0f);
    SERVO_SetLimits(&servoMuñeca, 0.0f, 180.0f);
    SERVO_SetLimits(&servoPinza, 10.0f, 170.0f);
}


/* Procesar los datos recibidos del guante */
void ControlBrazo_Procesar(const DatosGuante_t *datos,
                          uint8_t datosValidos,
                          uint32_t ultimoDatoValido)
{
    uint32_t ahora = HAL_GetTick();

    if (ahora - ultimoControl < PERIODO_CONTROL_MS)
        return;

    ultimoControl = ahora;

    if (datos == NULL || !datosValidos ||
        ahora - ultimoDatoValido > TIEMPO_SIN_DATOS_MS)
        return;


    /* Base: sensores flex del indice y medio */
    if (datos->indiceCerrado && !datos->medioCerrado)
        posicionBase -= PASO_BASE;

    else if (datos->medioCerrado && !datos->indiceCerrado)
        posicionBase += PASO_BASE;


    /* Hombro y codo */
    int absolutoX = abs(datos->angX);
    int absolutoY = abs(datos->angY);

    if (absolutoX > UMBRAL_INCLINACION &&
        absolutoX >= absolutoY + MARGEN_EJES)
    {
        posicionCodo -= CalcularPaso(datos->angX);
    }

    else if (absolutoY > UMBRAL_INCLINACION &&
             absolutoY >= absolutoX + MARGEN_EJES)
    {
        if (datos->angY > UMBRAL_INCLINACION)
            posicionHombro -= PASO_HOMBRO;

        else if (datos->angY < -UMBRAL_INCLINACION)
            posicionHombro += PASO_HOMBRO;
    }


    /* Muñeca: giro del eje Z */
    if (abs(datos->angX) <= MARGEN_INCLINACION_Z &&
        abs(datos->angY) <= MARGEN_INCLINACION_Z)
    {
        if (datos->angZ >= UMBRAL_Z_RAPIDO)
            posicionMuñeca += PASO_Z_RAPIDO;

        else if (datos->angZ >= UMBRAL_Z_LENTO)
            posicionMuñeca += PASO_Z_LENTO;

        else if (datos->angZ <= -UMBRAL_Z_RAPIDO)
            posicionMuñeca -= PASO_Z_RAPIDO;

        else if (datos->angZ <= -UMBRAL_Z_LENTO)
            posicionMuñeca -= PASO_Z_LENTO;
    }


    /* Limitar los movimientos */
    posicionBase = LimitarAngulo(posicionBase, 0, 180);
    posicionHombro = LimitarAngulo(posicionHombro, 0, 180);
    posicionCodo = LimitarAngulo(posicionCodo, 0, 180);
    posicionMuñeca = LimitarAngulo(posicionMuñeca, 0, 180);


    /* Actualizar las posiciones */
    SERVO_SetAngle(&servoBase, posicionBase);
    SERVO_SetAngle(&servoHombro, posicionHombro);
    SERVO_SetAngle(&servoCodo, posicionCodo);
    SERVO_SetAngle(&servoMuñeca, posicionMuñeca);


    /* Pinza: sensor flex anular */
    if (datos->anularCerrado)
        SERVO_SetAngle(&servoPinza, PINZA_CERRADA);
    else
        SERVO_SetAngle(&servoPinza, PINZA_ABIERTA);
}


/* Actualizar los servomotores */
void ControlBrazo_Update(void)
{
    SERVO_Update(&servoBase);
    SERVO_Update(&servoHombro);
    SERVO_Update(&servoCodo);
    SERVO_Update(&servoMuñeca);
    SERVO_Update(&servoPinza);
}


