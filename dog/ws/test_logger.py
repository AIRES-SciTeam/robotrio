from __future__ import annotations
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..src.runner.logger_fabric import Logger

def main(logger : Logger, dog, camera):
    logger.trace("Test TRACE")
    logger.debug("Test DEBUG")
    logger.info("Test INFO")
    logger.warning("Test WARNING")
    logger.error("Test ERROR")
    try:
        raise RuntimeError("Example error for logger test")
    except RuntimeError:
        logger.exception("Test EXCEPTION (caught)")
    logger.critical("Test CRITICAL")
