"""fix90 - CMP 90HX (GA102) fuse-repair toolchain.

Layers (each importable and testable without hardware):
  ga102kf   verified GA102 fuse knowledge (registers, row map, repair plans)
  iff       IFF record codec + decoder + replay simulator
  bar0      register backends (sysfs BAR0 mmap, JSON replay, in-memory SIM)
  pico      Pico glitcher serial client + in-memory SIM of the firmware
  sim       deterministic card / glitch-outcome simulator (dry-run world)
  classify  post-shot classification from register reads
  burn      the ONLY writer of OTP (guarded burner + append-only journal)
  campaign  orchestrator: baseline -> hunt -> golden -> pretest -> burn -> verify
  cli       command line

Safety invariants (enforced by tests):
  * Only fix90.burn writes OTP, and only when every gate reads open, the device is
    the authorised one, the plan validates and --execute was given.
  * fix90 never drives PEX_RST* and never writes config space itself.  After a
    power cycle an unbound card has no BAR and no memory decode; the campaign
    then calls the upstream restore_config() (BAR0 address + PCI_COMMAND.MEMORY
    only, refused while a driver is bound), unless --no-restore-decode is given.
  * The good/reference card (by UUID) is never written, whatever the flags say.
"""

__version__ = "0.1.0"
