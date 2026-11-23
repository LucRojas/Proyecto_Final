/**
 * @file app.h
 * @brief Arranque de la aplicación.
 *
 * @author Luciano Rojas
 * @date 2026-05
 */

#ifndef APP_H
#define APP_H

/**
 * @brief Inicializa la NVS y los drivers, crea las colas, los sets y el event group, y lanza
 *        las tareas.
 */
void app_iniciar(void);

#endif /* APP_H */
