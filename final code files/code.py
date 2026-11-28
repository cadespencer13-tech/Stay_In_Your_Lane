"""CircuitPython auto-run entry point. Change RUN_MODE in settings.py."""
import time

# Cold power-on: let the computer finish mounting CIRCUITPY before this code
# starts reading modules from it. Without this pause the drive sometimes
# showed up READ-ONLY on the computer after plugging in.
if time.monotonic() < 10:
    time.sleep(2.0)

import settings

if settings.RUN_MODE == 'diagnostics':
    import diagnostics
    diagnostics.run()
elif settings.RUN_MODE == 'robot':
    import robot_main
    robot_main.run()
else:
    raise ValueError('Set RUN_MODE to "diagnostics" or "robot" in settings.py')
