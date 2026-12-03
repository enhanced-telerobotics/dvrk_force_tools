"""Compatibility imports for the ForceN serial driver."""

from .forcen import FORCEN_BAUD, ForceNDriver

Driver = ForceNDriver
__all__ = ['Driver', 'FORCEN_BAUD', 'ForceNDriver']
