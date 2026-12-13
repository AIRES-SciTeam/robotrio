from __future__ import annotations

import time
from serial.serialutil import SerialException
import numpy as np
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from logging import Logger
    from xgolib import XGO_DOG
    from ..src.runner.camera_handler import CameraHandler


def main(logger : Logger, dog : XGO_DOG, camera : CameraHandler):
    dog.unload_allmotor()
    while True:
        try:
            poses = dog.read_motor() 
        except KeyboardInterrupt:
            break  
        except:
            pass
        if len(poses) != 15:
            continue
        logger.info(
            f"11 - {poses[0]:.2f}, 12 - {poses[1]:.2f}, 13 - {poses[2]:.2f}, "
            f"21 - {poses[3]:.2f}, 22 - {poses[4]:.2f}, 23 - {poses[5]:.2f}, "
            f"31 - {poses[6]:.2f}, 32 - {poses[7]:.2f}, 33 - {poses[8]:.2f}, "
            f"41 - {poses[9]:.2f}, 42 - {poses[10]:.2f}, 43 - {poses[11]:.2f}, "
            f"51 - {poses[12]:.2f}, 52 - {poses[13]:.2f}, 53 - {poses[14]:.2f}"
        )
    
