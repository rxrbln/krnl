# ALPS DualPoint v2 on the Latitude D800

The pad and pointing stick share the standard three-byte PS/2 relative
stream. No vendor command is needed for movement or physical buttons.
Keep both idle during identification and run as root.

    echo alpsprobe > /dev/hidctl
    cat /dev/hidctl

On the D800, expect `alps=dualpoint-v2 e6=000064 e7=6303c8 restored=1`.
The last field confirms that the standard settings and stream commands
succeeded. Move each device in turn and check that `aux_moves` increases
without `aux_errors` or `aux_unsynced`. The shared stream cannot name the
source of an individual packet.

The optional commands `alpstap` and `alpsnotap` request firmware tapping
on or off. They check the E7 signature again before changing settings.
A successful command confirms the exchange. Check the resulting taps
physically. Absolute reports and multitouch gestures are not enabled.
