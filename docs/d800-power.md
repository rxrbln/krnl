# Pentium M power management

On a single-CPU PC with one firmware processor and no MADT, match that
processor to CPU 0. Use the firmware performance table and respect the
firmware limit. Check `cpupower` for the range and current selection.
Banias and Dothan use a reference clock when available so frequency
changes do not affect timekeeping. Forcing `tsc` disables these changes.

The experimental `banias_c2` boot option accepts the D800 firmware C2
entry only on a single Banias with a legacy PIT, no active local APIC or
HPET, a PM timer at 0x808 and a 1 microsecond C2 entry at 0x814. Check
`cat /proc/cpuidle` for increasing C2 counts and residency. Omit the
option to return to HLT. C3 remains disabled.
