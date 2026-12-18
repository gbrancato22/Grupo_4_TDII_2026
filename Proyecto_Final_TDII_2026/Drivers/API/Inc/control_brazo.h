/*
 * control_brazo.h
 *
 *  Created on: 10 dic 2026
 *      Author: Gabriel Brancato / Maximo Altamiranda / Tomas Gandur
 */

#ifndef API_INC_CONTROL_BRAZO_H_
#define API_INC_CONTROL_BRAZO_H_


#ifndef CONTROL_BRAZO_H_
#define CONTROL_BRAZO_H_

#include "stm32f4xx_hal.h"
#include <stdint.h>

/* Datos recibidos desde el guante */
typedef struct
{
    int angX;
    int angY;
    int angZ;

    uint8_t indiceCerrado;
    uint8_t medioCerrado;
    uint8_t anularCerrado;

} DatosGuante_t;

/* Inicializar los cinco servomotores */
void ControlBrazo_Init(TIM_HandleTypeDef *htim1,
                      TIM_HandleTypeDef *htim4);

/* Procesar los datos y controlar el brazo */
void ControlBrazo_Procesar(const DatosGuante_t *datos,
                          uint8_t datosValidos,
                          uint32_t ultimoDatoValido);

/* Actualizar los servomotores */
void ControlBrazo_Update(void);

#endif

#endif /* API_INC_CONTROL_BRAZO_H_ */
