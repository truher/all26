# pylint: disable=C0116,C0413,E0401,R0914
"""This is the coprocessor main loop.

Each task is run by its own Looper, in its own thread.

You can't run this from the command line.  To run the app,
use the script called "runapp.py" in the raspberry_pi directory
(one level above this one).
"""

import time
from datetime import datetime
from threading import Event, Thread

import wpilib

from app.framework.looper_factory import LooperFactory
from app.util.banner import print_banner


def main() -> None:
    print_banner()
    print(f"[{datetime.now()}] *** Starting main.py")
    print(f"[{datetime.now()}] *** WPILib Version: {wpilib.__version__}")  # type: ignore

    # Event to shut down all threads
    done: Event = Event()
    try:
        threads = [Thread(target=l.run) for l in LooperFactory.get(done)]
        print(f"[{datetime.now()}] *** Starting looper threads")
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        print(f"[{datetime.now()}] *** All loopers have exited")
    finally:
        # Exit all threads cleanly.
        done.set()
        # Wait briefly for exits.
        time.sleep(1)
