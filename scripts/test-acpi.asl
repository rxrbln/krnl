// Tables of test-acpi.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
DefinitionBlock ("", "DSDT", 2, "KRNL", "ECTEST", 1)
{
  Name (LOG, 0)
  Scope (\_GPE) {
    Method (_L03) { LOG = LOG * 16 + 3 }
    Method (_E05) { LOG = LOG * 16 + 5 }
    Method (_L08) { LOG = LOG * 16 + 8 }
  }
  Device (\_SB.BED0) { Name (_HID, "KRNL0003") Name (_PRW, Package () { 8, 4 }) }
  Device (\_SB.EC0) {
    Name (_HID, EisaId ("PNP0C09"))
    Name (_GPE, 0x17)
    OperationRegion (ERAM, EmbeddedControl, 0, 0xFF)
    Field (ERAM, ByteAcc, Lock, Preserve) { Offset (0x10), BSTA, 8, TMP0, 16, , 3, BIT3, 1 }
    Method (_Q05) { LOG = LOG * 16 + 0xE Notify (EC0, TMP0) }
    Method (_Q1A) { LOG = LOG * 16 + 0xA BIT3 = 1 }
    Method (RD) { Return (TMP0) }
  }
  Device (\_SB.HKEY) {
    Name (_HID, "KRNL0004")
    Name (LEVL, 5)
    Method (PBLG) { Increment (LEVL) Return (LEVL) }
    Method (PBLS, 1) { LEVL = Arg0 }
    Method (_BQC) { Return (LEVL) }
  }
  Name (RSRC, Buffer () { 0x4C, 0x49, 0x4F, 0x4E, 5 })
  Name (RINT, 5)
  Method (PUT, 2) { Arg0 = Arg1 }
  Method (REFS) { // what is stored through a reference keeps its type, except in fields
    Local0 = 5
    PUT (RefOf (Local0), RSRC)
    PUT (RefOf (RINT), RSRC)
    Local1 = Buffer () { 0, 0, 0, 0 }
    CreateWordField (Local1, 1, WRD1)
    PUT (RefOf (WRD1), 0x1234)
    RSRC [0] = 0
    Local2 = Package (3) {}
    Local2 [0] = Local0
    Local2 [1] = RINT
    Local2 [2] = Local1
    Return (Local2)
  }
  Name (PICM, 0)
  Method (_PIC, 1) { PICM = Arg0 }
  Name (PRTA, 0x80) // disabled
  Name (PRTB, 11)
  Name (PRTC, 3)    // not offered
  Device (\_SB.LNKA) {
    Name (_HID, EisaId ("PNP0C0F"))
    Name (_UID, 1)
    Name (_PRS, ResourceTemplate () { IRQ (Level, ActiveLow, Shared) {3, 10, 11} })
    Method (_STA) { If (PRTA & 0x80) { Return (9) } Return (0xB) }
    Method (_CRS) { Name (BUF, ResourceTemplate () { IRQ (Level, ActiveLow, Shared) {} }) Return (BUF) }
    Method (_SRS, 1) { CreateWordField (Arg0, 1, IRQ0) FindSetRightBit (IRQ0, Local0) PRTA = Local0 - 1 }
  }
  Device (\_SB.LNKB) {
    Name (_HID, EisaId ("PNP0C0F"))
    Name (_UID, 2)
    Name (_PRS, ResourceTemplate () { Interrupt (ResourceConsumer, Level, ActiveHigh, Shared) {10, 11} })
    Method (_CRS) {
      Name (BUF, ResourceTemplate () { Interrupt (ResourceConsumer, Level, ActiveHigh, Shared, , , INTB) {0} })
      CreateDWordField (BUF, INTB._INT, IRQ0)
      IRQ0 = PRTB
      Return (BUF)
    }
    Method (_SRS, 1) { PRTB = 0xFF }
  }
  Device (\_SB.LNKC) {
    Name (_HID, EisaId ("PNP0C0F"))
    Name (_UID, 3)
    Name (_PRS, ResourceTemplate () { Interrupt (ResourceConsumer, Edge, ActiveLow, Exclusive) {11, 17, 18} })
    Method (_CRS) {
      Name (BUF, ResourceTemplate () { Interrupt (ResourceConsumer, Edge, ActiveLow, Exclusive, , , INTC) {0} })
      CreateDWordField (BUF, INTC._INT, IRQ0)
      IRQ0 = PRTC
      Return (BUF)
    }
    Method (_SRS, 1) { CreateDWordField (Arg0, 5, IRQ0) PRTC = IRQ0 }
  }
  Device (\_SB.LNKD) { // writes to a port that is refused
    Name (_HID, EisaId ("PNP0C0F"))
    OperationRegion (PICR, SystemIO, 0xA1, 1)
    Field (PICR, ByteAcc, NoLock, Preserve) { PMSK, 8 }
    Method (_STA) { Return (9) }
    Name (_PRS, ResourceTemplate () { IRQ (Level, ActiveLow, Shared) { 12 } })
    Method (_SRS, 1) { PMSK = 0 }
  }
  Device (\_SB.PCI0) {
    Name (_HID, EisaId ("PNP0A08"))
    Name (_CID, EisaId ("PNP0A03"))
    Name (_BBN, 0)
    Method (_PRT) {
      If (PICM) { Return (Package () { Package () { 0x1DFFFF, 0, Zero, 23 }, Package () { 0x1AFFFF, 1, Zero, 0x15 } }) }
      Return (Package () {
        Package () { 0x1BFFFF, 0, \_SB.LNKD, 0 },
        Package () { 0x1DFFFF, 0, \_SB.LNKA, 0 }, Package () { 0x1AFFFF, 1, \_SB.LNKB, 0 }, Package () { 0x1AFFFF, 2, \_SB.LNKC, 0 },
        Package () { 0x1AFFFF, 3, \_SB.LNKA, 0 }, Package () { 0x1AFFFF, 4, \_SB.LNKA, 0 } })
    }
    Device (RP01) { // leads to bus 2
      Name (_ADR, 0x1C0000)
      Method (_PRT) { Return (Package () { Package () { 0xFFFF, 0, Zero, 16 } }) }
      Device (SUB0) { Name (_ADR, 0) } // a device without a table
    }
    Device (RP02) { // an empty slot
      Name (_ADR, 0x1C0001)
      Method (_PRT) { Return (Package () { Package () { 0xFFFF, 0, Zero, 17 } }) }
    }
    Device (SATA) { Name (_ADR, 0x1F0002) }
  }
  Device (\_SB.DEV0) {
    Name (_HID, "KRNL0001")
    Name (_CID, Package () { EisaId ("PNP0C02"), "KRNL0002" })
    Name (_CRS, ResourceTemplate () {
      IRQ (Level, ActiveLow, Shared) {5}
      IO (Decode16, 0x300, 0x300, 1, 8)
      Memory32Fixed (ReadWrite, 0xFED00000, 0x400)
      Register (FFixedHW, 1, 2, 0x20, 3)
    })
    Method (FIB, 1, Serialized) {
      If (Arg0 < 2) { Return (Arg0) }
      Return (FIB (Arg0 - 1) + FIB (Arg0 - 2))
    }
    Method (SWAP, 2) {
      Local0 = Package (2) { }
      Local0 [0] = Arg1
      Local0 [1] = Arg0
      Return (DerefOf (Local0 [0]))
    }
    Method (SPIN) { While (1) { } Return (0) }
  }
}
