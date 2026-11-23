/**
 * @file mqtt_json.c
 * @brief Implementación del contrato JSON de MQTT.
 */

#include "mqtt_json.h"
#include "srv_hora.h"

#include <string.h>
#include <math.h>

#include "cJSON.h"

#define CALIB_BAT_V_DEF   5.0f  /* tensión de referencia por defecto aplicada en BAT+ */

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
 * @brief Serializa y libera el objeto.
 */
static char *json_a_texto(cJSON *root)
{
    char *txt = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return txt;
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

static void mqtt_add_number_or_null(cJSON *root, const char *name, float v, int dec, bool valid)
{
    if (valid) {
        mqtt_add_number(root, name, v, dec);
    } else {
        cJSON_AddNullToObject(root, name);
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
 * @brief Agrega "ts" (ms Unix) a partir del instante monotónico de la medición.
 */
static void mqtt_add_ts(cJSON *root, int64_t t_us)
{
    int64_t unix_ms;
    if (srv_hora_unix_ms(t_us, &unix_ms)) {
        cJSON_AddNumberToObject(root, "ts", (double)unix_ms);
    }
}

char *mqtt_json_sensores(const sensor_data_t *s)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    mqtt_add_ts(root, s->t_us);
    mqtt_add_number_or_null(root, "temp_c", s->temperatura_c, JSON_DEC_TEMP, s->valid_temp);
    mqtt_add_number_or_null(root, "ph", s->ph, JSON_DEC_PH, s->valid_ph);
    mqtt_add_number_or_null(root, "tds_ppm", s->tds_ppm, JSON_DEC_PPM, s->valid_tds);
    mqtt_add_number_or_null(root, "ntu", s->turbidez_ntu, JSON_DEC_NTU, s->valid_ntu);
    cJSON_AddBoolToObject(root, "tds_saturado", s->tds_saturado);
    cJSON_AddBoolToObject(root, "valid_temp", s->valid_temp);
    cJSON_AddBoolToObject(root, "valid_ph", s->valid_ph);
    cJSON_AddBoolToObject(root, "valid_tds", s->valid_tds);
    cJSON_AddBoolToObject(root, "valid_ntu", s->valid_ntu);
    cJSON_AddBoolToObject(root, "valid", s->valid);
    return json_a_texto(root);
}

char *mqtt_json_crudos(const sensor_data_t *s)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    mqtt_add_ts(root, s->t_us);
    mqtt_add_number_or_null(root, "temp_raw_c", s->temp_raw_c, JSON_DEC_TEMP, s->valid_temp);
    mqtt_add_number_or_null(root, "v_ph", s->v_ph, JSON_DEC_V, s->valid_ph);
    mqtt_add_number_or_null(root, "v_tds", s->v_tds, JSON_DEC_V, s->valid_tds);
    mqtt_add_number_or_null(root, "v_turb", s->v_turb, JSON_DEC_V, s->valid_ntu);
    return json_a_texto(root);
}

char *mqtt_json_alimentacion(const power_event_t *p)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    mqtt_add_ts(root, p->t_us);
    mqtt_add_number(root, "v", p->battery_voltage, JSON_DEC_V);
    cJSON_AddNumberToObject(root, "pct", p->battery_percent);
    cJSON_AddBoolToObject(root, "charging", p->charging);
    cJSON_AddBoolToObject(root, "present", p->present);
    cJSON_AddBoolToObject(root, "valid", p->valid);
    return json_a_texto(root);
}

char *mqtt_json_calib_ack(const calib_ack_t *a)
{
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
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
    return json_a_texto(root);
}

static cJSON *mqtt_add_calib_obj(cJSON *root, const char *name, bool calibrado)
{
    cJSON *obj = cJSON_AddObjectToObject(root, name);
    if (obj != NULL) {
        cJSON_AddBoolToObject(obj, "calibrado", calibrado);
    }
    return obj;
}

char *mqtt_json_calib_estado(const calib_estado_sensor_t *e, const calib_estado_bat_t *bat)
{
    if (e == NULL && bat == NULL) {
        return NULL;
    }
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    if (e != NULL) {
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
    if (bat != NULL) {
        cJSON *o = mqtt_add_calib_obj(root, "bat", bat->calibrado);
        mqtt_add_number_if(o, "factor_k", bat->factor_k, JSON_DEC_CONST);
    }
    if (e != NULL && e->sesion.abierta) {
        cJSON *o = cJSON_AddObjectToObject(root, "sesion");
        if (o != NULL) {
            cJSON_AddStringToObject(o, "sensor", mqtt_calib_sensor_name(e->sesion.sensor));
            mqtt_add_points(o, "puntos", e->sesion.puntos);
        }
    }
    return json_a_texto(root);
}

char *mqtt_json_sistema(const msg_sistema_t *m)
{
    static const char *const ESTADOS[] = {
        [SYSTEM_STATE_ACTIVO] = "activo",
        [SYSTEM_STATE_BAT_BAJA] = "bat_baja",
        [SYSTEM_STATE_ERROR] = "error",
    };
    cJSON *root = cJSON_CreateObject();
    if (root == NULL) {
        return NULL;
    }
    cJSON_AddStringToObject(root, "estado", (m->estado <= SYSTEM_STATE_ERROR) ? ESTADOS[m->estado] : "?");
    cJSON_AddStringToObject(root, "alimentacion", m->alimentacion_externa ? "externa" : "bateria");
    cJSON *fallas = cJSON_AddArrayToObject(root, "fallas");
    if (fallas != NULL) {
        if (m->falla_adc) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("adc"));
        }
        if (m->falla_ds18b20) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("ds18b20"));
        }
        if (m->falla_display) {
            cJSON_AddItemToArray(fallas, cJSON_CreateString("display"));
        }
    }
    return json_a_texto(root);
}

bool mqtt_json_parse_calib(const char *data, int len, calib_cmd_t *cmd, calib_err_t *err)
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

void mqtt_json_liberar(char *txt)
{
    cJSON_free(txt);
}
