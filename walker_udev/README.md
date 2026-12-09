# walker_udev: reglas udev de los sensores USB de Walkit

Los paquetes ROS del workspace abren los sensores serie por un nombre fijo, no por el
`/dev/ttyUSBx` que el kernel asigna (y que cambia en cada arranque o reconexión):

| Sensor                       | Enlace            | Lo usa                                                    |
|------------------------------|-------------------|-----------------------------------------------------------|
| Laser RPLidar A1             | `/dev/rplidar`    | `rplidar_ros` (`serial_port:=/dev/rplidar`, `walker_bringup/tmule/*.yaml`) |
| IMU WitMotion                | `/dev/witmotion`  | `witmotion_ros` (`port: witmotion`, `walker_bringup/config/wt901*.yaml`) |
| Maneta izquierda (Arduino)   | `/dev/left_handle`  | `walker_arduino/launch/left_handle.launch.py`  |
| Maneta derecha (Arduino)     | `/dev/right_handle` | `walker_arduino/launch/right_handle.launch.py` |
| Encoder rueda izquierda      | `/dev/left_wheel`   | `walker_arduino/launch/left_wheel.launch.py`   |
| Encoder rueda derecha        | `/dev/right_wheel`  | `walker_arduino/launch/right_wheel.launch.py`  |

Esos enlaces los crea udev a partir de un fichero de reglas. Esta carpeta contiene un
script que genera ese fichero (`walker.rules`) para tu máquina y tu cableado.

> ## ⚠️ Cada sensor debe ir SIEMPRE en el mismo puerto USB
>
> Las manetas, los encoders y la IMU usan el mismo adaptador USB-serie (CH340,
> `1a86:7523`), que no tiene número de serie. La **única** forma de distinguirlos es el
> puerto físico donde están enchufados. Por eso **todas** las reglas generadas van
> atadas al puerto (`KERNELS=="1-1.2.4.3"`, etc.).
>
> - Si cambias un sensor de puerto, de hub o de alargador, su `/dev/<nombre>` desaparece
>   o, peor, se asigna al sensor equivocado (p. ej. la maneta izquierda publicada como
>   derecha).
> - Etiqueta cables y puertos según el *Mapa de puertos* que el script escribe en la
>   cabecera de `walker.rules`.
> - Si cambias el cableado, el hub o el ordenador, **vuelve a generar las reglas**.

## 1. Generar `walker.rules`

Requisitos: Python 3, sin dependencias extra. No hace falta `sudo` para generar el
fichero (el script solo lee `/sys`).

1. Conecta **todos** los sensores en los puertos donde van a quedarse definitivamente.
2. Lanza el script:

   ```bash
   cd ~/workspace/walker_ws/src/WalKit/walker_udev
   ./create_walker_rules.py
   ```

3. El script muestra los dispositivos serie conectados y, para cada sensor, por orden:
   - te pide que **desconectes** ese sensor: detecta solo qué `ttyUSBx`/`ttyACMx`
     desaparece;
   - te pide que lo **conectes** de nuevo **en su puerto definitivo**: detecta el
     dispositivo que aparece y guarda su puerto USB e IDs.

   Si un sensor no está montado, escribe `s` + Enter para saltarlo.
4. Al terminar escribe `walker.rules` en la carpeta actual y lo muestra por pantalla.

Opciones útiles:

```bash
./create_walker_rules.py --list                          # solo lista lo conectado
./create_walker_rules.py -d left_handle right_handle     # solo algunos sensores
./create_walker_rules.py -o /tmp/walker.rules            # otro fichero de salida
./create_walker_rules.py -t 30                           # máx. 30 s de espera por paso
```

Ejemplo de regla generada:

```
# right_handle: /dev/ttyUSB3  1a86:7523  puerto 1-1.2.3  (USB Serial)
#   SOLO funciona conectado en el puerto USB 1-1.2.3
SUBSYSTEM=="tty", KERNELS=="1-1.2.3", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="right_handle", GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"
```

- `KERNELS` es el puerto físico; `idVendor`/`idProduct`, el modelo de adaptador.
- `SYMLINK+=` crea `/dev/<nombre>`.
- `GROUP="dialout"`, `MODE="0660"` dan acceso a los usuarios del grupo `dialout`.
- `ENV{ID_MM_DEVICE_IGNORE}="1"` evita que ModemManager abra el puerto.

## 2. Instalar las reglas

Las reglas locales de udev van en **`/etc/udev/rules.d/`** y deben acabar en `.rules`.
Se recomienda un prefijo numérico alto para que se apliquen después de las del sistema:

```bash
sudo cp walker.rules /etc/udev/rules.d/99-walker.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Solo la primera vez, añade tu usuario al grupo `dialout` y **cierra sesión y vuelve a
entrar** (o reinicia):

```bash
sudo usermod -aG dialout $USER
```

Si ya tenías otras reglas antiguas de Walkit (p. ej. una copia de
`examples/arduino_example.rules`), bórralas de `/etc/udev/rules.d/` para que no creen
enlaces duplicados o contradictorios.

## 3. Probar las reglas

Con todo conectado:

```bash
ls -l /dev/rplidar /dev/witmotion /dev/left_handle /dev/right_handle /dev/left_wheel /dev/right_wheel
```

Cada enlace debe apuntar a un `ttyUSBx`/`ttyACMx` distinto. Para comprobar que cada
nombre corresponde al sensor correcto:

- **Desconectar/conectar**: desconecta un sensor y repite el `ls -l`; solo debe
  desaparecer su enlace.
- **Leer la salida** de un Arduino (Ctrl+A, K para salir de `screen`):

  ```bash
  screen /dev/left_handle 115200
  ```

  Al apretar la maneta izquierda deben cambiar los valores; al girar la rueda
  derecha, los de `/dev/right_wheel`.
- **Con ROS**: lanza el nodo correspondiente, p. ej.
  `ros2 launch walker_arduino left_handle.launch.py`, y mira su topic.
- **Probar una regla sin desenchufar nada**: muestra qué reglas se aplican y el
  `SYMLINK` resultante.

  ```bash
  udevadm test $(udevadm info -q path -n /dev/ttyUSB0) 2>&1 | grep -iE 'walker|SYMLINK'
  ```

- **Comprobar la sintaxis** del fichero antes de instalarlo (systemd ≥ 254):

  ```bash
  udevadm verify walker.rules
  ```

## Problemas habituales

| Síntoma | Causa / solución |
|---------|------------------|
| No aparece ningún `/dev/<nombre>` | ¿Está en `/etc/udev/rules.d/` y acaba en `.rules`? Repite `reload-rules` + `trigger`. ¿Cambiaste el sensor de puerto? Vuelve a generar. |
| Un enlace apunta al sensor equivocado | Los sensores se han intercambiado de puerto. Devuélvelos a su sitio o regenera las reglas. |
| El puerto CH340 aparece y desaparece al momento | `brltty` lo captura (`dmesg` muestra "brltty"): `sudo apt remove brltty`. |
| `Permission denied` al abrir el puerto | `id` debe mostrar `dialout`; tras `usermod` hay que volver a iniciar sesión. |
| El script no detecta la desconexión | Mira si el dispositivo aparece en `./create_walker_rules.py --list`. Si no, no es un `ttyUSB`/`ttyACM` (revisa `dmesg -w` al conectarlo). |
| Ver todos los atributos de un dispositivo | `udevadm info --attribute-walk -n /dev/ttyUSB0` |

## Contenido de la carpeta

| Fichero | Qué es |
|---------|--------|
| `create_walker_rules.py` | Script interactivo que genera `walker.rules`. |
| `examples/arduino_example.rules` | Reglas escritas a mano en una máquina concreta (antes en `walker_arduino/scripts/`). Solo como referencia: los puertos `KERNELS` dependen de cada máquina. |
| `examples/arduino_notes_old.md` | Notas antiguas de `walker_arduino/scripts/Readme.md`. |

Para probar el script sin hardware se puede apuntar a un `/sys` simulado con la variable
de entorno `WALKER_UDEV_SYSFS=/ruta/a/fakesys`.
