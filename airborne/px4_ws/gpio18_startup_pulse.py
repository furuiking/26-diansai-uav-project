#!/usr/bin/env python3
"""Control physical 40-pin header pin 18 for startup-complete signalling."""

import argparse
import time

import Jetson.GPIO as GPIO


PIN = 18
PULSE_SECONDS = 5.0


def set_high():
    GPIO.setmode(GPIO.BOARD)
    GPIO.setup(PIN, GPIO.OUT, initial=GPIO.HIGH)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--high-only", action="store_true")
    args = parser.parse_args()
    set_high()
    if args.high_only:
        return
    GPIO.output(PIN, GPIO.LOW)
    time.sleep(PULSE_SECONDS)
    GPIO.output(PIN, GPIO.HIGH)


if __name__ == "__main__":
    main()
