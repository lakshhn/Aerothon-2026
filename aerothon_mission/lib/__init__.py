"""Engine library: flight, camera I/O, perception, viz, navigation.

Flat by design — each concern is one module. The mission ``phases`` drive these;
``config`` holds the few tunables. Nothing here hardcodes arena feature positions:
the only coordinates anywhere are the delivery-zone corners and the aircraft's own
spawn origin (both in ``config``); everything else is detected at run time.
"""
