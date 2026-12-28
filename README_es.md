# esphome-haverland

**Integración de ESPHome para los emisores térmicos Haverland RC-E, sin cambiar la placa
original.**

Un ESP32-S3 va junto a la placa de control del radiador (MARSAN-05). **Lee** el display, los
LEDs de estado y el relé, y **pulsa las teclas** con optoacopladores. El termostato y el
limitador de seguridad de fábrica siguen haciendo su trabajo. Home Assistant recibe una entidad
`climate` normal, y los botones del panel siguen funcionando a mano.

La documentación técnica está en inglés; este resumen está en castellano.
*[Read in English](README.md)*

> [!WARNING]
> Esto supone abrir un aparato conectado a 230 V y meter dentro una fuente de red. Hazlo solo
> si sabes trabajar con seguridad con tensión de red, siempre con el radiador
> **desenchufado**. Pierdes la garantía y lo haces bajo tu responsabilidad. Lee la sección de
> [seguridad](README.md#safety).

## Qué obtienes

- **Entidad `climate`** con modos **apagado**, **calor** (manual) y **auto** (el programa
  semanal del propio radiador). Consigna de 5 a 32 °C en pasos de 0,5 °C, en modo manual. La
  acción es *calentando* con el relé cerrado o si la placa pide calor; si no, *en espera*.
- **Temperatura de la habitación** que mide el propio radiador, con resolución de 0,5 °C. Solo
  está disponible mientras el display la muestra. Con el radiador o la luz del display
  apagados pasa a *desconocida* tras `temperature_timeout` (10 min por defecto). Mientras tanto, la entidad
  `climate` puede usar otro sensor de la habitación (`room_temperature_sensor`), por ejemplo
  uno de Home Assistant importado con `platform: homeassistant`.
- **Potencia estimada:** relé cerrado × potencia nominal (1000 W en un RC8E). Sirve para el
  panel de energía. Solo se publica cuando cambia el relé: para integrarla con
  `total_daily_energy` (o `integration`) hay que usar `method: left`, como en el ejemplo.
- Sensores de **relé**, **pide calor**, **texto del display** y **estado del panel**.
  El punto de «pide calor» parpadea mientras calienta: el sensor sigue encendido durante el
  parpadeo y se apaga 1 s después que el punto.
- **Luz del display** (interruptor, opción `display_light`): la enciende o apaga como la tecla
  ◀. Sigue también al panel: si alguien la apaga o enciende a mano, el interruptor cambia.
  Tras sus propias pulsaciones (un cambio desde Home Assistant), el ESP la deja como estaba.
- **Leer la temperatura con la luz apagada** (interruptor, opción `temperature_peek`,
  desactivado por defecto): enciende la luz un momento cada `temperature_peek_interval`
  (5 min por defecto) para leer la temperatura y la vuelve a apagar. Sin lectura (al arrancar
  el ESP), la primera es a los 10 s, y luego una por minuto hasta que lea.
- **Reposición tras un corte de luz.** La placa original siempre vuelve apagada y olvida la
  consigna manual. El ESP vuelve a poner el último modo y la última consigna, se hayan fijado
  desde Home Assistant o desde el panel. Si estaba apagado, sigue apagado y la consigna espera:
  cuando alguien lo enciende en el panel en modo manual y no pulsa ▲ ni ▼ en los 15 s siguientes,
  el ESP pone la última en lugar de dejar la de fábrica. Se desactiva todo con
  `restore_after_power_loss: false`.
- **Si solo se reinicia el ESP** (una actualización, un fallo), la placa sigue funcionando: el
  ESP no repone nada y deja el panel como está, también si está apagado. Si el reinicio dejó a
  medias un cambio pedido desde Home Assistant, lo retoma (tres intentos como mucho). Eso sí, ya
  no sabe la consigna manual. Muestra la última guardada y, en cuanto la pantalla está encendida
  en modo manual, pulsa ▲ una vez (la primera pulsación solo la enseña) para leer la real.

- **Quien usa el panel manda sobre el ESP.** Si alguien apaga el radiador con un cambio de Home
  Assistant a medias, o mientras arranca el ESP, se queda apagado; y lo que se cambia a mano es
  lo que se repone tras un corte de luz (una vez guardado: 1 s como mucho; la consigna y la luz, 3 s).

Cada cambio se hace como lo haría una persona: una pulsación cada vez, comprobando el display
antes de la siguiente. Si no puede leer el panel, el ESP no pulsa nada (salvo con la acción
`haverland.press_key`, que es de diagnóstico).

## Compatibilidad

| Radiador | Placa | Estado |
|---|---|---|
| Haverland RC8E (serie RC-E, manual de 2007) | MARSAN-05 | ✅ Funcionando a diario |
| Otros RC-E (RC4E … RC12E) | Probablemente MARSAN-05 | Debería funcionar; ajusta `heater_power`. |
| Otros modelos Haverland | ? | Sin probar. Mira la [guía para investigar otras placas](docs/reverse-engineering-guide.md). |

Si tu placa es distinta, abre un issue con fotos de las dos caras y el modelo. Así vemos si
se puede adaptar.

## Hardware

Hacen falta estas piezas:
- un ESP32-S3 DevKitC-1;
- 14 divisores de tensión (4,7 kΩ y 10 kΩ);
- 7 optoacopladores PC817;
- una resistencia de 1 kΩ entre GPIO0 y 3V3;
- una fuente HLK-PM01 con fusible y varistor.

Unos 20 hilos se sueldan a puntos de la placa original, sin cortar ni quitar nada. El
cableado, la lista de material, los planos de la perforada (en castellano) y los pasos de
puesta en marcha están en **[hardware/README.md](hardware/README.md)**.

## Instalación

```yaml
external_components:
  - source: github://iago-veiga/esphome-haverland@v0.4.0
    components: [haverland]

esp32:
  board: esp32-s3-devkitc-1
  variant: esp32s3
  framework:
    type: esp-idf

logger:
  hardware_uart: UART0

wifi:
  # ...
  power_save_mode: none   # obligatorio: con el ahorro de energía el ESP32-S3 se reinicia a ratos

climate:
  - platform: haverland
    id: radiador
    name: Radiador
    heater_power: 1000
    temperature:
      name: Temperatura
    power:
      name: Potencia
    relay:
      name: Calentando
    panel_state:
      name: Estado del panel
```

Tienes una configuración completa en [examples/haverland-rce.yaml](examples/haverland-rce.yaml).
Las opciones están explicadas en el [README en inglés](README.md#options).

**El estado del panel se publica en inglés:** `off`, `manual`, `program (comfort)`, etc.

## Licencia y marcas

El código va con licencia [MIT](LICENSE). La documentación, los planos y las fotos van con
[CC BY-SA 4.0](LICENSE-docs).

Es un proyecto independiente, sin relación con Haverland ni con Marsan Industrial. Los nombres
de producto se usan solo para indicar compatibilidad. Los manuales no se incluyen aquí; están
en la web del fabricante.
