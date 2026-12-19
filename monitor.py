#!/usr/bin/env python3
"""Consola serie sin dependencias.  ./monitor.py            interactiva
                                    ./monitor.py 8 t tel   envia comandos y escucha 8 s"""
import os, select, sys, termios, time

def abrir(puerto="/dev/ttyUSB0"):
    fd = os.open(puerto, os.O_RDWR | os.O_NOCTTY)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    return fd

def copiar(fd, seg):
    fin = time.time() + seg
    while time.time() < fin:
        if select.select([fd], [], [], 0.1)[0]:
            sys.stdout.write(os.read(fd, 512).decode(errors="replace")); sys.stdout.flush()

fd = abrir()
if len(sys.argv) > 1:
    copiar(fd, 5)                       # abrir el puerto suele reiniciar la placa
    for c in sys.argv[2:]:
        os.write(fd, (c + "\n").encode()); copiar(fd, 1)
    copiar(fd, float(sys.argv[1]))
else:
    while True:
        listo = select.select([fd, sys.stdin], [], [])[0]
        if fd in listo: sys.stdout.write(os.read(fd, 512).decode(errors="replace")); sys.stdout.flush()
        if sys.stdin in listo: os.write(fd, sys.stdin.readline().encode())
