/**
 * @file app.h
 * @brief Constructor de la aplicación: crea recursos compartidos y tasks.
 */

#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* =========================
 *          INCLUDES
 * ========================= */

#include <stdint.h>
#include <stdbool.h>

/* =========================
 *         FUNCIONES
 * ========================= */

/**
 * @brief Inicializa toda la aplicación
 *
 * Responsabilidades:
 * - Crear mutex
 * - Crear queues
 * - Crear event groups
 * - Inicializar drivers
 * - Inicializar módulos
 * - Crear tasks
 */
void app_iniciar(void);

#ifdef __cplusplus
}
#endif

#endif // APP_H