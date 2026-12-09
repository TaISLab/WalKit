#!/usr/bin/env python3
"""Interactive generator of the udev rules for the Walkit serial sensors.

Run it with every sensor plugged in. For each device it asks you to unplug it
and plug it back; the tty that disappears and reappears is that device. With
the USB data of every device it writes a rules file that gives each one the
fixed name the ROS packages of the workspace expect (/dev/rplidar,
/dev/witmotion, /dev/left_handle, ...).

Only the Python standard library is used, and no root access is needed: the
script reads /sys. Installing the resulting file needs sudo (see README.md).
"""

import argparse
import datetime
import os
import select
import sys
import time

# (symlink, description shown to the user). The symlink is the name under /dev
# that the rest of the workspace uses.
DEVICES = [
    ("rplidar", "Laser RPLidar"),
    ("witmotion", "IMU WitMotion"),
    ("left_handle", "Maneta IZQUIERDA (Arduino)"),
    ("right_handle", "Maneta DERECHA (Arduino)"),
    ("left_wheel", "Encoder rueda IZQUIERDA (Arduino)"),
    ("right_wheel", "Encoder rueda DERECHA (Arduino)"),
]

# The sysfs root can be changed to test the script without hardware.
SYSFS = os.environ.get("WALKER_UDEV_SYSFS", "/sys")
TTY_PREFIXES = ("ttyUSB", "ttyACM")
POLL_PERIOD = 0.3      # s between scans of /sys
SETTLE_TIME = 1.5      # s to wait after a change so every node is created/removed

RULE_OPTS = 'GROUP="dialout", MODE="0660", ENV{ID_MM_DEVICE_IGNORE}="1"'


# --------------------------------------------------------------------------- #
# sysfs helpers
# --------------------------------------------------------------------------- #
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ""


def usb_info(tty):
    """USB data of the device behind /dev/<tty>, or None if not a USB device."""
    dev = os.path.realpath(os.path.join(SYSFS, "class", "tty", tty, "device"))
    # Walk up from the interface until the USB device itself (has idVendor).
    while dev and dev != "/" and not os.path.isfile(os.path.join(dev, "idVendor")):
        dev = os.path.dirname(dev)
    if not dev or dev == "/":
        return None
    return {
        "tty": tty,
        "kernels": os.path.basename(dev),          # physical port, e.g. 1-1.2.4.3
        "vendor": _read(os.path.join(dev, "idVendor")),
        "product": _read(os.path.join(dev, "idProduct")),
        "serial": _read(os.path.join(dev, "serial")),
        "manufacturer": _read(os.path.join(dev, "manufacturer")),
        "product_name": _read(os.path.join(dev, "product")),
    }


def scan():
    """{tty: usb_info} of the serial USB devices currently connected."""
    found = {}
    try:
        names = os.listdir(os.path.join(SYSFS, "class", "tty"))
    except OSError:
        names = []
    for name in sorted(names):
        if name.startswith(TTY_PREFIXES):
            info = usb_info(name)
            if info:
                found[name] = info
    return found


def describe(info):
    text = f"/dev/{info['tty']}  {info['vendor']}:{info['product']}  puerto {info['kernels']}"
    label = " ".join(x for x in (info["manufacturer"], info["product_name"]) if x)
    if label:
        text += f"  ({label})"
    if info["serial"]:
        text += f"  serie {info['serial']}"
    return text


# --------------------------------------------------------------------------- #
# interaction
# --------------------------------------------------------------------------- #
def user_typed():
    """Line typed by the user (without blocking), or None."""
    if not sys.stdin.isatty():
        return None
    ready, _, _ = select.select([sys.stdin], [], [], 0)
    if ready:
        return sys.stdin.readline().strip().lower()
    return None


def wait_change(before, want, timeout):
    """Wait until some tty disappears (want='gone') or appears (want='new').

    Returns the list of ttys that changed, or None if the user typed 's'
    (skip) or the timeout ran out.
    """
    start = time.time()
    while timeout <= 0 or time.time() - start < timeout:
        typed = user_typed()
        if typed == "s":
            return None
        now = scan()
        changed = (set(before) - set(now)) if want == "gone" else (set(now) - set(before))
        if changed:
            time.sleep(SETTLE_TIME)          # let a whole hub/multi-port device settle
            now = scan()
            changed = (set(before) - set(now)) if want == "gone" else (set(now) - set(before))
            if changed:
                return sorted(changed)
        time.sleep(POLL_PERIOD)
    return None


def choose(ttys, infos, question):
    """Ask the user which tty is the right one when several changed at once."""
    print(f"  Han cambiado varios dispositivos a la vez: {question}")
    for i, tty in enumerate(ttys, 1):
        print(f"    {i}) {describe(infos[tty])}")
    while True:
        answer = input("  Número (o 's' para saltar): ").strip().lower()
        if answer == "s":
            return None
        if answer.isdigit() and 1 <= int(answer) <= len(ttys):
            return ttys[int(answer) - 1]


def identify(name, label, timeout):
    """Unplug/replug cycle for one device. Returns its usb_info or None."""
    print()
    print("=" * 72)
    print(f"  {label}  ->  /dev/{name}")
    print("=" * 72)

    before = scan()
    print(f"  DESCONECTA ahora el cable USB de: {label}")
    print("  (escribe 's' + Enter para saltar este dispositivo)")
    gone = wait_change(before, "gone", timeout)
    if not gone:
        print("  -> Saltado.")
        return None
    if len(gone) > 1:
        print(f"  Aviso: han desaparecido {len(gone)} puertos ({', '.join(gone)}).")
        print("  ¿Hay un hub USB o un dispositivo con varios puertos?")
    print(f"  Detectado: desaparece /dev/{', /dev/'.join(gone)}")

    unplugged = scan()
    print(f"  CONECTA de nuevo: {label}  (en el puerto donde vaya a quedarse)")
    new = wait_change(unplugged, "new", timeout)
    if not new:
        print("  -> No se ha detectado la reconexión. Saltado.")
        return None
    current = scan()
    tty = new[0] if len(new) == 1 else choose(new, current, f"¿cuál es {label}?")
    if tty is None:
        print("  -> Saltado.")
        return None
    info = current[tty]
    print(f"  OK: {describe(info)}")
    return info


# --------------------------------------------------------------------------- #
# rules
# --------------------------------------------------------------------------- #
PORT_WARNING = [
    "# " + "!" * 70,
    "# !!  IMPRESCINDIBLE: CADA SENSOR DEBE IR SIEMPRE EN EL MISMO PUERTO USB  !!",
    "# " + "!" * 70,
    "# Las manetas, los encoders y la IMU usan el mismo adaptador USB-serie",
    "# (CH340, 1a86:7523, sin numero de serie): la UNICA forma de distinguirlos",
    "# es el puerto fisico donde estan enchufados (KERNELS). Por eso TODAS las",
    "# reglas de este fichero van atadas al puerto.",
    "#  - Si cambias un sensor de puerto, de hub o de cable alargador, su",
    "#    /dev/<nombre> deja de aparecer o, peor, aparece con el sensor EQUIVOCADO",
    "#    (p.ej. la maneta izquierda publicada como derecha).",
    "#  - Si cambias el cableado o el ordenador, vuelve a generar este fichero con",
    "#    walker_udev/create_walker_rules.py.",
]


def build_rules(found):
    """Text of the rules file. found: {symlink: usb_info}.

    Every rule is bound to the physical USB port (KERNELS) as well as to the
    vendor:product IDs: several sensors share the same CH340 adapter with no
    serial number, so the port is the only reliable way to tell them apart.
    """
    lines = [
        "# udev rules for the Walkit serial sensors.",
        f"# Generated by walker_udev/create_walker_rules.py on "
        f"{datetime.datetime.now():%Y-%m-%d %H:%M}.",
        "# Install: sudo cp walker.rules /etc/udev/rules.d/99-walker.rules",
        "#          sudo udevadm control --reload-rules && sudo udevadm trigger",
        "#",
    ] + PORT_WARNING + [
        "#",
        "# Mapa de puertos (dispositivo -> puerto USB KERNELS):",
    ]
    for name, label in DEVICES:
        if name in found:
            lines.append(f"#   /dev/{name:<13} -> {found[name]['kernels']:<14} {label}")
    lines.append("")

    for name, _label in DEVICES:
        info = found.get(name)
        if info is None:
            continue
        lines.append(f"# {name}: {describe(info)}")
        lines.append(f"#   SOLO funciona conectado en el puerto USB {info['kernels']}")
        lines.append(
            f'SUBSYSTEM=="tty", KERNELS=="{info["kernels"]}", '
            f'ATTRS{{idVendor}}=="{info["vendor"]}", ATTRS{{idProduct}}=="{info["product"]}", '
            f'SYMLINK+="{name}", {RULE_OPTS}')
        lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(
        description="Genera walker.rules identificando los sensores USB de Walkit "
                    "(desconectar / conectar cada uno).")
    parser.add_argument("-o", "--output", default="walker.rules",
                        help="fichero de salida (por defecto ./walker.rules)")
    parser.add_argument("-d", "--devices", nargs="+", metavar="NAME",
                        choices=[n for n, _ in DEVICES],
                        help="solo estos dispositivos (por defecto todos): "
                             + ", ".join(n for n, _ in DEVICES))
    parser.add_argument("-t", "--timeout", type=float, default=0,
                        help="segundos de espera por cada paso (0 = sin límite)")
    parser.add_argument("-l", "--list", action="store_true",
                        help="solo lista los dispositivos serie conectados y sale")
    args = parser.parse_args()

    connected = scan()
    if args.list:
        for info in connected.values():
            print(describe(info))
        if not connected:
            print("No hay dispositivos /dev/ttyUSB* ni /dev/ttyACM* conectados.")
        return 0

    wanted = [(n, l) for n, l in DEVICES if not args.devices or n in args.devices]
    print("Generador de reglas udev de Walkit")
    print("----------------------------------")
    print("Conecta TODOS los sensores en los puertos USB donde van a quedarse.")
    print("Las reglas se atan al puerto físico: al reconectar cada sensor, hazlo en")
    print("el puerto DEFINITIVO, y no lo cambies de sitio después.")
    print("Dispositivos serie conectados ahora mismo:")
    for info in connected.values():
        print("  " + describe(info))
    if not connected:
        print("  (ninguno)")
    print(f"\nSe van a identificar: {', '.join(n for n, _ in wanted)}")
    try:
        input("Pulsa Enter para empezar (Ctrl+C para cancelar)... ")
    except EOFError:
        return 1

    found = {}
    try:
        for name, label in wanted:
            info = identify(name, label, args.timeout)
            if info:
                repeated = [n for n, i in found.items() if i["tty"] == info["tty"]]
                if repeated:
                    print(f"  ¡Ojo! Es el mismo puerto que {repeated[0]}. Se ignora.")
                    continue
                found[name] = info
    except KeyboardInterrupt:
        print("\nCancelado. No se ha escrito nada.")
        return 1

    if not found:
        print("\nNo se ha identificado ningún dispositivo. No se escribe nada.")
        return 1

    text = build_rules(found)
    with open(args.output, "w") as f:
        f.write(text)

    print()
    print("=" * 72)
    print(f"Escrito {os.path.abspath(args.output)}:")
    print()
    print(text)
    missing = [n for n, _ in wanted if n not in found]
    if missing:
        print(f"Sin regla (saltados): {', '.join(missing)}")
    print("RECUERDA: las reglas van atadas al PUERTO USB. Cada sensor debe conectarse")
    print("SIEMPRE en el mismo puerto (y hub) donde lo has reconectado ahora.")
    print("Etiqueta los cables/puertos según el 'Mapa de puertos' de arriba.")
    print("\nInstálalo con:")
    print(f"  sudo cp {args.output} /etc/udev/rules.d/99-walker.rules")
    print("  sudo udevadm control --reload-rules && sudo udevadm trigger")
    return 0


if __name__ == "__main__":
    sys.exit(main())
