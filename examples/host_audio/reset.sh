#!/bin/bash

# Find ports (macOS uses /dev/tty.usbmodem*, Linux uses /dev/ttyACM*)
if [[ "$OSTYPE" == "darwin"* ]]; then
  PORTS=$(ls /dev/tty.usbmodem* 2>/dev/null)
  STTY_FLAG="-f"
else
  PORTS=$(ls /dev/ttyACM* 2>/dev/null)
  STTY_FLAG="-F"
fi

if [ -z "$PORTS" ]; then
  echo "Error: No Pico USB serial ports found."
  exit 1
fi

for PORT in $PORTS; do
  echo "Sending 1200 baud reset to $PORT..."
  stty $STTY_FLAG "$PORT" 1200
done
