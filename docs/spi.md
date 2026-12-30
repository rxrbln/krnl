# SPI

`spi-srv` serves the chips on the SPI buses of a board:

| Path | |
|---|---|
| `/dev/spi/ctl` | the chips: number, name, mode, the rate they run at and the highest one they stand, their node in the devicetree |
| `/dev/spi/<n>` | a chip, for programs with `kCapHwCtl`; flash (`spi-nor`) for those with `kCapBlk` |
| `/dev/hwmon/spi` | the sensors among them (MAX31722, MAX31723) |

A transaction is a `SpiReq` with the number of bytes and the bytes to send (`include/abi/spi.h`). The chip stays selected
until all of them are out; the bytes that came in at the same time are read back. Or it asks for a number of bytes that the
chip sends after them, as flash does after a command.

Rate and mode belong to the chip, not to the bus: a slow sensor and a fast converter share one, and the bus is set for
each transaction. A program opens a chip and cannot run it faster than it stands.

A bus is a `BusOps` in `spi/`. The chips on it come from the board: on one without a devicetree the driver asks the
HAL for them (`SpiCall`), which also drives their selects. So the driver reaches only the chips that the board names, by any
pin and with either polarity. `init` starts the server when there is a bus, before `blk-srv`, which looks for flash on it.
