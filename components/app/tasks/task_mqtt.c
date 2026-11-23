/**
 * @file task_mqtt.c
 * @brief Publicación de telemetría por MQTT hacia el dashboard (Node-RED + Mosquitto).
 *
 * Reutiliza la conectividad WiFi ya existente (drv_wifi). Cuando el equipo está
 * conectado levanta un cliente esp-mqtt con Last Will Testament sobre el tópico
 * de estado, publica "online" (retenido) al conectar y serializa a JSON las
 * mediciones que recibe por las colas de fan-out.
 *
 * La conexión se mantiene en ambos modos de alimentación (a batería el WiFi opera
 * en modem-sleep máximo) y cada medición se publica al obtenerse.
 *
 * ts: hora de la medición en ms desde la época Unix (UTC), sincronizada por SNTP.
 * Se omite mientras la hora no esté sincronizada.
 *
 * Contrato de tópicos (device id = "agua01"):
 *   ca/agua01/estado                    -> "online"/"offline" (LWT, QoS1, retenido)
 *   ca/agua01/telemetria/sensores       -> {ts, temp_c, ph, tds_ppm, ntu, tds_saturado, valid_temp, valid_ph,
 *                                           valid_tds, valid_ntu, valid}
 *   ca/agua01/telemetria/crudos         -> {ts, temp_raw_c, v_ph, v_tds, v_turb} (null si la lectura falló)
 *   ca/agua01/telemetria/alimentacion   -> {ts, v, pct, charging, present, valid}
 *   ca/agua01/cmd/calibracion           <- {"sensor":"temp","point":"bajo"} | {"sensor":"temp","point":"alto","ref":39.6}
 *                                          | {"sensor":"ph","point":4|7|10} | {"sensor":"tds","ec":1413}
 *                                          | {"sensor":"turb","point":"clear"} | {"sensor":"bat"[,"v":5.02]}
 *                                          | {"sensor":"<sensor>","action":"reset"|"cancel"} (cancel: no en bat)
 *   ca/agua01/cmd/calibracion/respuesta -> {sensor, action, point, estado:"esperando"}
 *                                          | {sensor, action, point, ok, value[, error][, datos del sensor]}
 *   ca/agua01/calibracion/estado        -> constantes y sesión abierta por sensor (QoS1, retenido)
 *
 * Contrato completo: 04-LinuxEmbebido/calibracion/06_almacenamiento_y_contrato.md.
 *
 * Configuración del broker: por defecto MQTT_BROKER_URI_DEFAULT y las credenciales
 * de mqtt_secretos.h (no versionado). Puede sobreescribirse persistiendo en NVS
 * (namespace "mqtt_cfg") las claves "uri", "user" y "pass".
 */

#include "task_mqtt.h"
#include "app_shared.h"
#include "drv_wifi.h"

#if !__has_include("mqtt_secretos.h")
#error "Falta components/app/mqtt_secretos.h: copiar mqtt_secretos.h.ejemplo y completar las credenciales del broker"
#endif
#include "mqtt_secretos.h"

#include "freertos/semphr.h"
#include "mqtt_client.h"
#include "cJSON.h"
#include "nvs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_netif_sntp.h"

#include <string.h>
#include <math.h>
#include <sys/time.h>

#define DEVICE_ID "agua01"

/* Broker por defecto: servidor RPi, resuelto por mDNS. Sobreescribible por NVS. */
#define MQTT_BROKER_URI_DEFAULT "mqtt://wq-server.local:1883"

#define TOPIC_STATUS    "ca/" DEVICE_ID "/estado"
#define TOPIC_SENSORS   "ca/" DEVICE_ID "/telemetria/sensores"
#define TOPIC_RAW       "ca/" DEVICE_ID "/telemetria/crudos"
#define TOPIC_POWER     "ca/" DEVICE_ID "/telemetria/alimentacion"
#define TOPIC_CALIB     "ca/" DEVICE_ID "/cmd/calibracion"
#define TOPIC_CALIB_ACK "ca/" DEVICE_ID "/cmd/calibracion/respuesta"
#define TOPIC_CALIB_EST "ca/" DEVICE_ID "/calibracion/estado"

#define MQTT_STATUS_OFFLINE "offline"
#define MQTT_STATUS_ONLINE  "online"

#define MQTT_WIFI_POLL_MS 1000  /* espera de la conexión WiFi antes de arrancar el cliente */

#define SNTP_SERVER          "pool.ntp.org"
#define TIME_VALID_MIN_EPOCH 1700000000 /* hora anterior a esta: no sincronizada */

#define CALIB_BAT_V_DEF   5.0   /* tensión de referencia por defecto aplicada en BAT+ */

#define CALIB_SENSOR_N (CALIB_SENSOR_BAT + 1)

/* Decimales publicados: los float se redondean para que cJSON no imprima los dígitos espurios
 * de la conversión a double (1.65f -> 1.6499999761581421). Por debajo de la resolución de
 * cada medición: ADS1115 125 uV, DS18B20 0,0625 °C. */
#define JSON_DEC_V      4 /* tensiones (V) */
#define JSON_DEC_TEMP   3 /* °C */
#define JSON_DEC_PH     3
#define JSON_DEC_PPM    0 /* exactitud ±100 ppm (DFRobot) */
#define JSON_DEC_NTU    0 /* ~0,9 NTU por paso del ADC cerca de 0 NTU */
#define JSON_DEC_CONST  4 /* ganancia, K, factores (adimensionales) */
#define JSON_DEC_SLOPE  5 /* V/pH */
#define JSON_DEC_PCT    1

static const char *TAG = "TASK_MQTT";

static esp_mqtt_client_handle_t s_client;
static volatile bool s_connected;
static bool s_client_started;
static bool s_sntp_started;
static SemaphoreHandle_t s_conn_sem; /* conexión al broker: publicar el estado de calibración */

static calib_estado_sensor_t s_estado_sensor;
static calib_estado_bat_t s_estado_bat;
static bool s_has_estado_sensor;
static bool s_has_estado_bat;

/* Leídas desde el handler de eventos de esp-mqtt: sensor + 1, 0 = ninguno. */
static volatile uint8_t s_sesion_abierta;
static volatile uint8_t s_espera_en_curso;

/* Orden de publicación de los puntos (el del procedimiento). */
static const calib_point_t CALIB_POINT_ORDER[] = {
    CALIB_POINT_TEMP_BAJO, CALIB_POINT_TEMP_ALTO,
    CALIB_POINT_PH_7, CALIB_POINT_PH_4, CALIB_POINT_PH_10,
    CALIB_POINT_TURB_CLEAR,
};

static const char *const CALIB_AUX_NAMES[CALIB_SENSOR_N][CALIB_ACK_AUX_N] = {
    [CALIB_SENSOR_TEMP] = { "offset_c" },
    [CALIB_SENSOR_PH]   = { "tension_ph7_v", "pct_acida", "pct_basica" },
    [CALIB_SENSOR_TDS]  = { "v" },
    [CALIB_SENSOR_BAT]  = { "v_medida" },
};

static const uint8_t CALIB_AUX_DEC[CALIB_SENSOR_N][CALIB_ACK_AUX_N] = {
    [CALIB_SENSOR_TEMP] = { JSON_DEC_TEMP },
    [CALIB_SENSOR_PH]   = { JSON_DEC_V, JSON_DEC_PCT, JSON_DEC_PCT },
    [CALIB_SENSOR_TDS]  = { JSON_DEC_V },
    [CALIB_SENSOR_BAT]  = { JSON_DEC_V },
};

/* value: T_raw o ganancia (temp), V (pH, turbidez), K (TDS), k (batería) */
#define JSON_DEC_ACK_VALUE 4

/**
 * @brief Carga la configuración del broker desde NVS, con valores por defecto.
 */
static void mqtt_load_cfg(char *uri, size_t uri_len,
                          char *user, size_t user_len,
                          char *pass, size_t pass_len)
{
    strlcpy(uri, MQTT_BROKER_URI_DEFAULT, uri_len);
    strlcpy(user, MQTT_USER_DEFAULT, user_len);
    strlcpy(pass, MQTT_PASS_DEFAULT, pass_len);

    nvs_handle_t h;
    if (nvs_open("mqtt_cfg", NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGI(TAG, "Sin config MQTT en NVS, usando defaults (%s)", uri);
        return;
    }

    size_t len = uri_len;
    nvs_get_str(h, "uri", uri, &len);
    len = user_len;
    nvs_get_str(h, "user", user, &len);
    len = pass_len;
    nvs_get_str(h, "pass", pass, &len);
    nvs_close(h);
}

static const char *mqtt_calib_sensor_name(calib_sensor_t sensor)
{
    switch (sensor) {
        case CALIB_SENSOR_TEMP: return "temp";
        case CALIB_SENSOR_PH:   return "ph";
        case CALIB_SENSOR_TDS:  return "tds";
        case CALIB_SENSOR_TURB: return "turb";
        case CALIB_SENSOR_BAT:  return "bat";
    }
    return "?";
}

static const char *mqtt_calib_action_name(calib_action_t action)
{
    switch (action) {
        case CALIB_ACTION_POINT:  return "point";
        case CALIB_ACTION_RESET:  return "reset";
        case CALIB_ACTION_CANCEL: return "cancel";
    }
    return "?";
}

static const char *mqtt_calib_err_text(calib_err_t err)
{
    switch (err) {
        case CALIB_ERR_NONE:            return "";
        case CALIB_ERR_SISTEMA:         return "sistema en error";
        case CALIB_ERR_OCUPADO:         return "ocupado";
        case CALIB_ERR_SESION_TEMP:     return "sesion abierta de temperatura";
        case CALIB_ERR_SESION_PH:       return "sesion abierta de ph";
        case CALIB_ERR_LECTURA:         return "fallo de lectura";
        case CALIB_ERR_INESTABLE:       return "inestable";
        case CALIB_ERR_CANCELADO:       return "cancelado";
        case CALIB_ERR_TEMP_RANGO:      return "temperatura fuera de rango";
        case CALIB_ERR_REF_RANGO:       return "referencia fuera de rango";
        case CALIB_ERR_FALTA_BAJO:      return "falta punto bajo";
        case CALIB_ERR_PUNTO_INVALIDO:  return "punto invalido";
        case CALIB_ERR_NO_CORRESPONDE:  return "no corresponde al punto";
        case CALIB_ERR_PUNTOS_CERCANOS: return "puntos muy cercanos";
        case CALIB_ERR_RANGO:           return "fuera de rango";
        case CALIB_ERR_RANGO_SENSOR:    return "fuera de rango del sensor";
        case CALIB_ERR_NVS:             return "error de NVS";
    }
    return "?";
}

/**
 * @brief Punto como valor JSON: número en pH, texto en temperatura y turbidez.
 */
static cJSON *mqtt_point_json(calib_point_t point)
{
    switch (point) {
        case CALIB_POINT_TEMP_BAJO:  return cJSON_CreateString("bajo");
        case CALIB_POINT_TEMP_ALTO:  return cJSON_CreateString("alto");
        case CALIB_POINT_PH_4:       return cJSON_CreateNumber(4);
        case CALIB_POINT_PH_7:       return cJSON_CreateNumber(7);
        case CALIB_POINT_PH_10:      return cJSON_CreateNumber(10);
        case CALIB_POINT_TURB_CLEAR: return cJSON_CreateString("clear");
        case CALIB_POINT_NONE:       break;
    }
    return NULL;
}

static void mqtt_add_points(cJSON *root, const char *name, uint8_t mask)
{
    cJSON *arr = cJSON_AddArrayToObject(root, name);
    for (size_t i = 0; arr != NULL && i < sizeof(CALIB_POINT_ORDER) / sizeof(CALIB_POINT_ORDER[0]); i++) {
        if (mask & CALIB_POINT_BIT(CALIB_POINT_ORDER[i])) {
            cJSON_AddItemToArray(arr, mqtt_point_json(CALIB_POINT_ORDER[i]));
        }
    }
}

static void mqtt_add_number(cJSON *root, const char *name, float v, int dec)
{
    double scale = pow(10.0, dec);
    cJSON_AddNumberToObject(root, name, round((double)v * scale) / scale);
}

static void mqtt_add_number_if(cJSON *root, const char *name, float v, int dec)
{
    if (name != NULL && !isnan(v)) {
        mqtt_add_number(root, name, v, dec);
    }
}

static bool mqtt_parse_calib_point(const cJSON *root, calib_cmd_t *cmd, calib_err_t *err)
{
    const cJSON *point = cJSON_GetObjectItem(root, "point");
    const cJSON *ref = cJSON_GetObjectItem(root, "ref");
    const cJSON *ec = cJSON_GetObjectItem(root, "ec");
    const cJSON *v = cJSON_GetObjectItem(root, "v");

    switch (cmd->sensor) {
        case CALIB_SENSOR_TEMP:
            if (cJSON_IsString(point) && strcmp(point->valuestring, "bajo") == 0) {
                cmd->point = CALIB_POINT_TEMP_BAJO;
                return true;
            }
            if (cJSON_IsString(point) && strcmp(point->valuestring, "alto") == 0 && cJSON_IsNumber(ref)) {
                cmd->point = CALIB_POINT_TEMP_ALTO;
                cmd->ref = (float)ref->valuedouble;
                return true;
            }
            return false;
        case CALIB_SENSOR_PH:
            if (!cJSON_IsNumber(point)) {
                return false;
            }
            if (point->valuedouble == 4.0) {
                cmd->point = CALIB_POINT_PH_4;
            } else if (point->valuedouble == 7.0) {
                cmd->point = CALIB_POINT_PH_7;
            } else if (point->valuedouble == 10.0) {
                cmd->point = CALIB_POINT_PH_10;
            } else {
                *err = CALIB_ERR_PUNTO_INVALIDO;
            }
            return true;
        case CALIB_SENSOR_TDS:
            if (!cJSON_IsNumber(ec)) {
                return false;
            }
            cmd->ref = (float)ec->valuedouble;
            return true;
        case CALIB_SENSOR_TURB:
            cmd->point = CALIB_POINT_TURB_CLEAR;
            return cJSON_IsString(point) && strcmp(point->valuestring, "clear") == 0;
        case CALIB_SENSOR_BAT:
            cmd->ref = CALIB_BAT_V_DEF;
            if (v == NULL) {
                return true;
            }
            cmd->ref = (float)v->valuedouble;
            return cJSON_IsNumber(v);
    }
    return false;
}

/**
 * @brief Interpreta un comando de calibración JSON.
 * @return false si el comando es inválido. Con true, err != CALIB_ERR_NONE indica un
 *         comando bien formado que se rechaza sin pasarlo a la tarea (se responde err).
 */
static bool mqtt_parse_calib(const char *data, int len, calib_cmd_t *cmd, calib_err_t *err)
{
    cJSON *root = cJSON_ParseWithLength(data, len);
    if (root == NULL) {
        return false;
    }

    *cmd = (calib_cmd_t){ .point = CALIB_POINT_NONE, .ref = 0.0f };
    *err = CALIB_ERR_NONE;
    bool ok = false;
    const cJSON *sensor = cJSON_GetObjectItem(root, "sensor");
    const cJSON *action = cJSON_GetObjectItem(root, "action");

    if (cJSON_IsString(sensor)) {
        for (int i = 0; i < CALIB_SENSOR_N; i++) {
            if (strcmp(sensor->valuestring, mqtt_calib_sensor_name((calib_sensor_t)i)) == 0) {
                cmd->sensor = (calib_sensor_t)i;
                ok = true;
                break;
            }
        }
    }

    if (ok) {
        if (action == NULL || (cJSON_IsString(action) && strcmp(action->valuestring, "point") == 0)) {
            cmd->action = CALIB_ACTION_POINT;
            ok = mqtt_parse_calib_point(root, cmd, err);
        } else if (cJSON_IsString(action) && strcmp(action->valuestring, "reset") == 0) {
            cmd->action = CALIB_ACTION_RESET;
        } else if (cJSON_IsString(action) && strcmp(action->valuestring, "cancel") == 0 &&
                   cmd->sensor != CALIB_SENSOR_BAT) {
            cmd->action = CALIB_ACTION_CANCEL;
        } else {
            ok = false;
        }
    }

    cJSON_Delete(root);
    return ok;
}

static void mqtt_publish_calib_ack(const calib_ack_t *a);

/**
 * @brief Un sensor a la vez: task_power no ve las sesiones ni las esperas de task_sensor.
 */
static calib_err_t mqtt_calib_bat_bloqueo(void)
{
    if (s_espera_en_curso != 0) {
        return CALIB_ERR_OCUPADO;
    }
    if (s_sesion_abierta == CALIB_SENSOR_TEMP + 1) {
        return CALIB_ERR_SESION_TEMP;
    }
    if (s_sesion_abierta == CALIB_SENSOR_PH + 1) {
        return CALIB_ERR_SESION_PH;
    }
    return CALIB_ERR_NONE;
}

static void mqtt_reject_calib(const calib_cmd_t *cmd, calib_err_t err)
{
    calib_ack_t ack;
    calib_ack_init(&ack, cmd);
    ack.err = err;
    mqtt_publish_calib_ack(&ack);
}

static void mqtt_handle_data(const esp_mqtt_event_handle_t event)
{
    if (event->topic_len != (int)strlen(TOPIC_CALIB) ||
        strncmp(event->topic, TOPIC_CALIB, event->topic_len) != 0) {
        return;
    }
    if (event->current_data_offset != 0 || event->data_len != event->total_data_len) {
        ESP_LOGW(TAG, "Comando de calibracion fragmentado, descartado");
        return;
    }

    calib_cmd_t cmd;
    calib_err_t err;
    if (!mqtt_parse_calib(event->data, event->data_len, &cmd, &err)) {
        ESP_LOGW(TAG, "Comando de calibracion invalido: %.*s", event->data_len, event->data);
        esp_mqtt_client_publish(s_client, TOPIC_CALIB_ACK, "{\"ok\":false,\"error\":\"comando invalido\"}", 0, 1, 0);
        return;
    }
    if (err == CALIB_ERR_NONE && cmd.sensor == CALIB_SENSOR_BAT && cmd.action == CALIB_ACTION_POINT) {
        err = mqtt_calib_bat_bloqueo();
    }
    if (err != CALIB_ERR_NONE) {
        mqtt_reject_calib(&cmd, err);
        return;
    }
    QueueHandle_t dest = (cmd.sensor == CALIB_SENSOR_BAT) ? calib_bat_queue : calib_cmd_queue;
    if (xQueueSend(dest, &cmd, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Cola de calibracion llena, comando descartado");
        mqtt_reject_calib(&cmd, CALIB_ERR_OCUPADO);
    }
}

static void mqtt_log_error(const esp_mqtt_error_codes_t *err)
{
    if (err->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED) {
        const char *motivo = "?";
        switch (err->connect_return_code) {
            case MQTT_CONNECTION_REFUSE_PROTOCOL:           motivo = "protocolo no soportado"; break;
            case MQTT_CONNECTION_REFUSE_ID_REJECTED:        motivo = "client id rechazado"; break;
            case MQTT_CONNECTION_REFUSE_SERVER_UNAVAILABLE: motivo = "servidor no disponible"; break;
            case MQTT_CONNECTION_REFUSE_BAD_USERNAME:       motivo = "usuario o contrasena incorrectos"; break;
            case MQTT_CONNECTION_REFUSE_NOT_AUTHORIZED:     motivo = "no autorizado"; break;
            default: break;
        }
        ESP_LOGW(TAG, "Broker rechazo la conexion: %s", motivo);
    } else if (err->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
        ESP_LOGW(TAG, "Error de transporte MQTT (esp-tls 0x%x, errno %d)",
                 err->esp_tls_last_esp_err, err->esp_transport_sock_errno);
    } else {
        ESP_LOGW(TAG, "Error de MQTT (tipo %d)", err->error_type);
    }
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)handler_args;
    (void)base;

    switch ((esp_mqtt_event_id_t)event_id) {
        case MQTT_EVENT_CONNECTED:
            s_connected = true;
            esp_mqtt_client_publish(s_client, TOPIC_STATUS, MQTT_STATUS_ONLINE, 0, 1, 1);
            esp_mqtt_client_subscribe(s_client, TOPIC_CALIB, 1);
            xSemaphoreGive(s_conn_sem);
            ESP_LOGI(TAG, "Conectado al broker MQTT");
            break;
        case MQTT_EVENT_DATA:
            mqtt_handle_data((esp_mqtt_event_handle_t)event_data);
            break;
        case MQTT_EVENT_DISCONNECTED:
            s_connected = false;
            ESP_LOGW(TAG, "Desconectado del broker MQTT");
            break;
        case MQTT_EVENT_ERROR:
            mqtt_log_error(((esp_mqtt_event_handle_t)event_data)->error_handle);
            break;
        default:
            break;
    }
}

/**
 * @brief Publica un objeto JSON en un tópico y libera la cadena.
 */
static void mqtt_publish_json(const char *topic, cJSON *root, int qos, int retain)
{
    if (root == NULL) {
        return;
    }
    char *payload = cJSON_PrintUnformatted(root);
    if (payload != NULL) {
        esp_mqtt_client_publish(s_client, topic, payload, 0, qos, retain);
        cJSON_free(payload);
    }
    cJSON_Delete(root);
}

static bool mqtt_time_valid(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec >= TIME_VALID_MIN_EPOCH;
}

/**
 * @brief Agrega "ts" (ms Unix) a partir del instante monotónico de la medición.
 */
static void mqtt_add_ts(cJSON *root, int64_t t_us)
{
    if (!mqtt_time_valid()) {
        return;
    }
    struct timeval tv;
    gettimeofday(&tv, NULL);
    int64_t now_ms = (int64_t)tv.tv_sec * 1000 + tv.tv_usec / 1000;
    int64_t age_ms = (esp_timer_get_time() - t_us) / 1000;
    cJSON_AddNumberToObject(root, "ts", (double)(now_ms - age_ms));
}

static void mqtt_publish_sensors(const sensor_data_t *s, int qos)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    mqtt_add_ts(root, s->t_us);
    mqtt_add_number(root, "temp_c", s->temperatura_c, JSON_DEC_TEMP);
    mqtt_add_number(root, "ph", s->ph, JSON_DEC_PH);
    mqtt_add_number(root, "tds_ppm", s->tds_ppm, JSON_DEC_PPM);
    mqtt_add_number(root, "ntu", s->turbidez_ntu, JSON_DEC_NTU);
    cJSON_AddBoolToObject(root, "tds_saturado", s->tds_saturado);
    cJSON_AddBoolToObject(root, "valid_temp", s->valid_temp);
    cJSON_AddBoolToObject(root, "valid_ph", s->valid_ph);
    cJSON_AddBoolToObject(root, "valid_tds", s->valid_tds);
    cJSON_AddBoolToObject(root, "valid_ntu", s->valid_ntu);
    cJSON_AddBoolToObject(root, "valid", s->valid);
    mqtt_publish_json(TOPIC_SENSORS, root, qos, 0);
}

static void mqtt_add_number_or_null(cJSON *root, const char *name, float v, int dec, bool valid)
{
    if (valid) {
        mqtt_add_number(root, name, v, dec);
    } else {
        cJSON_AddNullToObject(root, name);
    }
}

static void mqtt_publish_raw(const sensor_data_t *s, int qos)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    mqtt_add_ts(root, s->t_us);
    mqtt_add_number_or_null(root, "temp_raw_c", s->temp_raw_c, JSON_DEC_TEMP, s->valid_temp);
    mqtt_add_number_or_null(root, "v_ph", s->v_ph, JSON_DEC_V, s->valid_ph);
    mqtt_add_number_or_null(root, "v_tds", s->v_tds, JSON_DEC_V, s->valid_tds);
    mqtt_add_number_or_null(root, "v_turb", s->v_turb, JSON_DEC_V, s->valid_ntu);
    mqtt_publish_json(TOPIC_RAW, root, qos, 0);
}

static void mqtt_publish_power(const power_event_t *p, int qos)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    mqtt_add_ts(root, p->t_us);
    mqtt_add_number(root, "v", p->battery_voltage, JSON_DEC_V);
    cJSON_AddNumberToObject(root, "pct", p->battery_percent);
    cJSON_AddBoolToObject(root, "charging", p->charging);
    cJSON_AddBoolToObject(root, "present", p->present);
    cJSON_AddBoolToObject(root, "valid", p->valid);
    mqtt_publish_json(TOPIC_POWER, root, qos, 0);
}

static void mqtt_publish_calib_ack(const calib_ack_t *a)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    cJSON_AddStringToObject(root, "sensor", mqtt_calib_sensor_name(a->cmd.sensor));
    cJSON_AddStringToObject(root, "action", mqtt_calib_action_name(a->cmd.action));
    cJSON *point = mqtt_point_json(a->cmd.point);
    if (point != NULL) {
        cJSON_AddItemToObject(root, "point", point);
    }

    if (a->esperando) {
        cJSON_AddStringToObject(root, "estado", "esperando");
    } else {
        cJSON_AddBoolToObject(root, "ok", a->ok);
        if (!a->ok) {
            cJSON_AddStringToObject(root, "error", mqtt_calib_err_text(a->err));
        }
        mqtt_add_number_if(root, "value", a->value, JSON_DEC_ACK_VALUE);
        for (int i = 0; i < CALIB_ACK_AUX_N; i++) {
            mqtt_add_number_if(root, CALIB_AUX_NAMES[a->cmd.sensor][i], a->aux[i], CALIB_AUX_DEC[a->cmd.sensor][i]);
        }
        mqtt_add_number_if(root, "temp", a->temp, JSON_DEC_TEMP);
        if (a->has_faltan) {
            mqtt_add_points(root, "faltan", a->faltan);
        }
    }
    mqtt_publish_json(TOPIC_CALIB_ACK, root, 1, 0);
}

/**
 * @brief Sigue las esperas de estabilidad en curso (para bloquear la calibración de batería).
 */
static void mqtt_track_calib_ack(const calib_ack_t *a)
{
    if (a->esperando) {
        s_espera_en_curso = a->cmd.sensor + 1;
    } else if (a->cmd.action == CALIB_ACTION_POINT && a->err != CALIB_ERR_OCUPADO &&
               s_espera_en_curso == a->cmd.sensor + 1) {
        s_espera_en_curso = 0;
    }
}

static cJSON *mqtt_add_calib_obj(cJSON *root, const char *name, bool calibrado)
{
    cJSON *obj = cJSON_AddObjectToObject(root, name);
    if (obj != NULL) {
        cJSON_AddBoolToObject(obj, "calibrado", calibrado);
    }
    return obj;
}

static void mqtt_publish_calib_estado(void)
{
    if (!s_connected || (!s_has_estado_sensor && !s_has_estado_bat)) {
        return;
    }
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return;
    }
    if (s_has_estado_sensor) {
        const calib_estado_sensor_t *e = &s_estado_sensor;
        cJSON *o = mqtt_add_calib_obj(root, "temp", e->temp.calibrado);
        mqtt_add_number_if(o, "ganancia", e->temp.ganancia, JSON_DEC_CONST);
        mqtt_add_number_if(o, "offset_c", e->temp.offset_c, JSON_DEC_TEMP);

        o = mqtt_add_calib_obj(root, "ph", e->ph.calibrado);
        mqtt_add_number_if(o, "tension_ph7_v", e->ph.tension_ph7_v, JSON_DEC_V);
        mqtt_add_number_if(o, "pendiente_acida_v_ph", e->ph.pendiente_acida_v_ph, JSON_DEC_SLOPE);
        mqtt_add_number_if(o, "pendiente_basica_v_ph", e->ph.pendiente_basica_v_ph, JSON_DEC_SLOPE);
        mqtt_add_number_if(o, "pct_acida", e->ph.pct_acida, JSON_DEC_PCT);
        mqtt_add_number_if(o, "pct_basica", e->ph.pct_basica, JSON_DEC_PCT);

        o = mqtt_add_calib_obj(root, "tds", e->tds.calibrado);
        mqtt_add_number_if(o, "constante_k", e->tds.constante_k, JSON_DEC_CONST);

        o = mqtt_add_calib_obj(root, "turb", e->turb.calibrado);
        mqtt_add_number_if(o, "tension_agua_limpia_v", e->turb.tension_agua_limpia_v, JSON_DEC_V);
    }
    if (s_has_estado_bat) {
        cJSON *o = mqtt_add_calib_obj(root, "bat", s_estado_bat.calibrado);
        mqtt_add_number_if(o, "factor_k", s_estado_bat.factor_k, JSON_DEC_CONST);
    }
    if (s_has_estado_sensor && s_estado_sensor.sesion.abierta) {
        cJSON *o = cJSON_AddObjectToObject(root, "sesion");
        if (o != NULL) {
            cJSON_AddStringToObject(o, "sensor", mqtt_calib_sensor_name(s_estado_sensor.sesion.sensor));
            mqtt_add_points(o, "puntos", s_estado_sensor.sesion.puntos);
        }
    }
    mqtt_publish_json(TOPIC_CALIB_EST, root, 1, 1);
}

static void mqtt_init_client(void)
{
    static char uri[128];
    static char user[48];
    static char pass[64];
    mqtt_load_cfg(uri, sizeof(uri), user, sizeof(user), pass, sizeof(pass));

    s_conn_sem = xSemaphoreCreateBinary();
    xQueueAddToSet(s_conn_sem, mqtt_queue_set);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = uri,
        .credentials.client_id = DEVICE_ID,
        .session.last_will = {
            .topic = TOPIC_STATUS,
            .msg = MQTT_STATUS_OFFLINE,
            .msg_len = sizeof(MQTT_STATUS_OFFLINE) - 1,
            .qos = 1,
            .retain = 1,
        },
    };
    if (user[0] != '\0') {
        cfg.credentials.username = user;
        cfg.credentials.authentication.password = pass;
    }

    s_client = esp_mqtt_client_init(&cfg);
    if (s_client == NULL) {
        ESP_LOGE(TAG, "No se pudo inicializar el cliente MQTT");
        return;
    }
    esp_mqtt_client_register_event(s_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    ESP_LOGI(TAG, "Cliente MQTT configurado (%s)", uri);
}

/**
 * @brief Arranca SNTP y el cliente MQTT la primera vez que hay WiFi.
 *        Luego el cliente se reconecta solo ante cortes de la red.
 */
static void mqtt_link_service(void)
{
    if (s_client_started || drv_wifi_get_status() != DRV_WIFI_STATUS_CONECTADO) {
        return;
    }
    if (!s_sntp_started) {
        esp_sntp_config_t sntp_cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG(SNTP_SERVER);
        s_sntp_started = esp_netif_sntp_init(&sntp_cfg) == ESP_OK;
    }
    esp_mqtt_client_start(s_client);
    s_client_started = true;
}

static void mqtt_run(void)
{
    mqtt_link_service();

    /* Hasta arrancar el cliente se consulta el WiFi; luego solo se espera a las colas. */
    TickType_t timeout = s_client_started ? portMAX_DELAY : pdMS_TO_TICKS(MQTT_WIFI_POLL_MS);
    QueueSetMemberHandle_t member = xQueueSelectFromSet(mqtt_queue_set, timeout);

    if (member == sensor_data_mqtt_queue) {
        sensor_data_t sensors;
        if (xQueueReceive(sensor_data_mqtt_queue, &sensors, 0) == pdTRUE && s_connected) {
            mqtt_publish_sensors(&sensors, 0);
            mqtt_publish_raw(&sensors, 0);
        }
    } else if (member == power_event_mqtt_queue) {
        power_event_t power;
        if (xQueueReceive(power_event_mqtt_queue, &power, 0) == pdTRUE && s_connected) {
            mqtt_publish_power(&power, 0);
        }
    } else if (member == calib_ack_queue) {
        calib_ack_t ack;
        if (xQueueReceive(calib_ack_queue, &ack, 0) == pdTRUE) {
            mqtt_track_calib_ack(&ack);
            if (s_connected) {
                mqtt_publish_calib_ack(&ack);
            }
        }
    } else if (member == calib_estado_sensor_queue) {
        if (xQueueReceive(calib_estado_sensor_queue, &s_estado_sensor, 0) == pdTRUE) {
            s_has_estado_sensor = true;
            s_sesion_abierta = s_estado_sensor.sesion.abierta ? s_estado_sensor.sesion.sensor + 1 : 0;
            mqtt_publish_calib_estado();
        }
    } else if (member == calib_estado_bat_queue) {
        if (xQueueReceive(calib_estado_bat_queue, &s_estado_bat, 0) == pdTRUE) {
            s_has_estado_bat = true;
            mqtt_publish_calib_estado();
        }
    } else if (member == s_conn_sem) {
        xSemaphoreTake(s_conn_sem, 0);
        mqtt_publish_calib_estado();
    }
}

void task_mqtt(void *pvParameters)
{
    (void)pvParameters;

    mqtt_init_client();
    if (s_client == NULL) {
        vTaskDelete(NULL);
        return;
    }

    while (1) {
        mqtt_run();
    }
}
