# Memoria Flash (4 MB)

Tabla de particiones: `partitions.csv`.

```
0x000000 ┌─────────────────┐
         │   Bootloader    │
0x008000 ├─────────────────┤
         │ Tabla de part.  │ (4 KB)
0x009000 ├─────────────────┤
         │      NVS        │ (24 KB) calibración, redes WiFi, config MQTT
0x00F000 ├─────────────────┤
         │    phy_init     │ (4 KB)
0x010000 ├─────────────────┤
         │    factory      │ (~3,9 MB = 0x3F0000) firmware
0x400000 └─────────────────┘
```

Namespaces de la NVS:

| Namespace    | Claves                          | Contenido                            |
|--------------|---------------------------------|--------------------------------------|
| `sensor_cal` | `temp`, `ph`, `tds`, `turb`, `bat` | registro de calibración de cada sensor |
| `wifi_cfg`   | `nets`                          | hasta 5 redes guardadas              |
| `mqtt_cfg`   | `uri`, `user`, `pass`           | broker (opcional, sobreescribe el valor por defecto) |
