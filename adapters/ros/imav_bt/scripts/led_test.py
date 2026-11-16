#!/usr/bin/env python3
"""Standalone GPIO test: pisca o LED da missao 3 no pino fisico 12 (BOARD)."""
import argparse
import time

import Jetson.GPIO as GPIO

LED_PIN = 12


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pin", type=int, default=LED_PIN, help="pino fisico BOARD")
    parser.add_argument("--blinks", type=int, default=5)
    parser.add_argument("--interval", type=float, default=0.5, help="segundos ligado/desligado")
    args = parser.parse_args()

    GPIO.setwarnings(True)
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(args.pin, GPIO.OUT, initial=GPIO.LOW)

    try:
        for i in range(args.blinks):
            GPIO.output(args.pin, GPIO.HIGH)
            print(f"LED ON  (pino {args.pin}, {i + 1}/{args.blinks})")
            time.sleep(args.interval)
            GPIO.output(args.pin, GPIO.LOW)
            print(f"LED OFF (pino {args.pin}, {i + 1}/{args.blinks})")
            time.sleep(args.interval)
    finally:
        GPIO.cleanup([args.pin])


if __name__ == "__main__":
    main()
