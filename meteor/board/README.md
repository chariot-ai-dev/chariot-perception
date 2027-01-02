# The accelerator without administrator rights (BeagleBone AI-64)

**This repository installs nothing of it.** Put in by hand and proven on one board: start with the older entry and with this one, then the
network as an ordinary user without any capability (`NoNewPrivs`), all five ranges through `/dev/uio0`, none through `/dev/mem`, at the
speed it has as root. The kernel (6.12) has the module `uio_pdrv_genirq`.

TI's library maps physical memory through `/dev/mem`. Who may open that (`CAP_SYS_RAWIO`) reaches the memory of every process.
Here the same five ranges come from a device of their own, which a group may open. `ti_access.cc` looks for it by name, compares
its list with ours, and uses `/dev/mem` only where there is no such device.

| File | Goes to | What |
|---|---|---|
| `chair-accelerator.dtso` | compiled (`dtc -@`) as `.dtbo` into the boot partition's `overlays/` | the five ranges as a UIO device |
| `chair-accelerator.modprobe.conf` | `/etc/modprobe.d/chair-accelerator.conf` | the driver takes our node |
| `chair-accelerator.modules-load.conf` | `/etc/modules-load.d/chair-accelerator.conf` | the driver is loaded at the start |
| `zz-chair-accelerator.rules` | `/etc/udev/rules.d/` | device files for the group `chair-accel`. Read after the image's `uio.rules`, hence `zz` |

**The group.** No package makes it yet: `groupadd --system chair-accel` BEFORE the rules are read, and the process's user as a member.

**Message channels.** TI's library makes `/dev/rpmsgN` while it runs and opens each at once, some ms before udev has given it to the group.
`ti_open.cc` therefore stands in the place of `open()` and tries again for up to a second, for these files only.

**Pictures over the network** (`rawudp://`, tests) need `net.core.rmem_max` of at least 1048576: as root the process goes over the limit by
itself, without rights it cannot, and about one picture in ten was lost. The log says so at the start.

**Change of the boot files.** One more name at the END of the line `fdtoverlays` of the default entry in `extlinux.conf`. Copy the old entry
under a label of its own first, as the earlier changes did. Then restart.

**Going back.** Take the name out of the line and restart; the other three files do nothing without the node. If the board does not
start, choose the older entry in the boot menu: that needs the serial console.

**If the overlay does not load.** File missing: U-Boot should say so and go on, then there is no device, the process falls back to
`/dev/mem`, has no right to it and reports `NO_RUNTIME` with the reason; everything else of the chair runs. If applying it fails half
way, U-Boot may be left with a broken tree and not start Linux: hence the check with `fdtoverlay` against the board's own tree before
every change, and the older entry. Neither case has been tried.

**What a process in this group can still do.** Disturb the accelerator's cores and whatever they serve: descriptors, spinlocks and
messages are in its reach, and the group's rule covers the message channels of all cores. It cannot reach the kernel's memory or that
of other processes through these files. Picture buffers are found by physical address, so a core that is told a wrong address could
still write elsewhere: the cores themselves are not fenced in by this.

**After a crash.** TI's library leaves its three semaphores in `/dev/shm`, possibly taken. `take_accelerator` removes them once it holds
the lock file. Made by root before, they cannot be removed by another user: after a first start as root, restart the board or remove
them. A hardware spinlock that a dead process held is reported by its number; only a restart of the board frees it.
**Killed in full work, the process leaves its networks loaded in the C7x.** Measured with SIGKILL from a fresh start of the board: nine dead runs,
the tenth start fails with "Create state function failed" (`NO_RUNTIME`), and so does every later one. On a board that had run for hours four
were enough, for a reason not known. Fourteen clean stops (SIGTERM) in a row left nothing. The C7x alone cannot be restarted: the kernel answers a
stop with an I/O error. Only a restart of the board helps. So: stop the process with time to end, and limit the tries after crashes.

Programs of others (TI's demos) do not know the lock file: never run one beside the chair.
