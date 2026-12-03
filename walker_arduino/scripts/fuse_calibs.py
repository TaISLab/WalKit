#!/usr/bin/env python3
"""
Fusiona varios archivos CSV con la misma cabecera en un único archivo,
ordenando las filas por el valor de la primera columna antes de escribir.

Uso:
    python fuse_calibs.py salida.csv entrada1.csv entrada2.csv ...
    python fuse_calibs.py salida.csv *.csv
    python fuse_calibs.py salida.csv *.csv --descendente
    python fuse_calibs.py salida.csv *.csv --sin-verificar
"""

import argparse
import csv
import sys
from pathlib import Path


def clave_orden(valor):
    """Clave de ordenación: números primero (por valor), luego texto (alfabético)."""
    valor = valor.strip()
    try:
        return (0, float(valor), "")
    except ValueError:
        return (1, 0.0, valor.casefold())


def fusionar(salida, entradas, delimitador=",", codificacion="utf-8",
             verificar=True, descendente=False):
    salida = Path(salida)
    entradas = [Path(e) for e in entradas]

    if not entradas:
        sys.exit("Error: no se indicó ningún archivo de entrada.")

    # Evitar sobrescribir una entrada por accidente
    if salida.resolve() in [e.resolve() for e in entradas]:
        sys.exit("Error: el archivo de salida no puede ser también una entrada.")

    cabecera_ref = None
    filas = []

    # 1) Leer y fusionar todas las filas en memoria
    for ruta in entradas:
        with open(ruta, newline="", encoding=codificacion) as f_in:
            lector = csv.reader(f_in, delimiter=delimitador)

            try:
                cabecera = next(lector)
            except StopIteration:
                print(f"Aviso: '{ruta}' está vacío, se omite.", file=sys.stderr)
                continue

            if cabecera_ref is None:
                cabecera_ref = cabecera
            elif verificar and cabecera != cabecera_ref:
                sys.exit(
                    f"Error: la cabecera de '{ruta}' no coincide con la del primer archivo.\n"
                    f"  Esperada: {cabecera_ref}\n"
                    f"  Encontrada: {cabecera}\n"
                    f"Usa --sin-verificar para ignorar esta comprobación."
                )

            n_antes = len(filas)
            for fila in lector:
                if not fila:  # línea vacía
                    continue
                filas.append(fila)

            print(f"  + {ruta} ({len(filas) - n_antes} filas)", file=sys.stderr)

    if cabecera_ref is None:
        sys.exit("Error: ninguno de los archivos tenía contenido.")

    # 2) Ordenar por la primera columna (sort es estable)
    filas.sort(key=lambda f: clave_orden(f[0]) if f else (2, 0.0, ""),
               reverse=descendente)

    # 3) Escribir el resultado
    with open(salida, "w", newline="", encoding=codificacion) as f_out:
        escritor = csv.writer(f_out, delimiter=delimitador)
        escritor.writerow(cabecera_ref)
        escritor.writerows(filas)

    orden = "descendente" if descendente else "ascendente"
    print(f"Listo: {len(filas)} filas ordenadas ({orden}) por '{cabecera_ref[0]}' "
          f"escritas en '{salida}'.", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(
        description="Fusiona CSV con cabecera común y ordena por la primera columna."
    )
    parser.add_argument("salida", help="Archivo CSV de salida")
    parser.add_argument("entradas", nargs="+", help="Archivos CSV de entrada")
    parser.add_argument("--delimitador", default=",", help="Separador de campos (por defecto ',')")
    parser.add_argument("--codificacion", default="utf-8",
                        help="Codificación de los archivos (por defecto utf-8; prueba 'latin-1' si falla)")
    parser.add_argument("--sin-verificar", action="store_true",
                        help="No comprobar que todas las cabeceras son iguales")
    parser.add_argument("--descendente", action="store_true",
                        help="Ordenar de mayor a menor en lugar de ascendente")
    args = parser.parse_args()

    fusionar(
        args.salida,
        args.entradas,
        delimitador=args.delimitador,
        codificacion=args.codificacion,
        verificar=not args.sin_verificar,
        descendente=args.descendente,
    )


if __name__ == "__main__":
    main()