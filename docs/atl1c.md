# Atheros AR8131 and AR8132 Ethernet

The driver first reads the station address provided by firmware. If the
address is invalid, it checks again after reset and tries to reload it
from the device when available.

Some PXE firmware leaves the address unavailable when it hands control
back to a local disk. For this case, add an optional per-device boot
argument such as `atl=0100:020000000001`. Replace the example with the
adapter's own address. The four hexadecimal digits encode the PCI bus
and device/function (01:00.0 here). The twelve digits after the colon
encode the six MAC bytes in network order.

A valid hardware address always wins. An invalid or multicast fallback
cannot enable the interface. The driver logs when it uses the supplied
address and does not write it to nonvolatile storage.
