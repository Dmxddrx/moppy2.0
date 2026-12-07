
#!/usr/bin/env python3

from gpiozero import Button
from signal import pause

button = Button(
    3,
    pull_up=True,
    bounce_time=0.15
)

button.when_pressed = lambda: print(
    "BUTTON PRESSED", flush=True
)

button.when_released = lambda: print(
    "BUTTON RELEASED", flush=True
)

print("Moppy GPIO power button test is ready.")
print("Press the physical button.")
print("Press Ctrl+C to stop.")

try:
    pause()
except KeyboardInterrupt:
    print("\nTest stopped.")
finally:
    button.close()
