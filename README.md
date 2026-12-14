# sky1-zhouyi-v3-driver

Linux kernel driver (`aipu`) for the **Zhouyi V3 NPU** (X2_1204MP3: 3 cores × 4 TECs) in the
**CIX Sky1 / P1** SoC (CD8180 / CD8160).

It is derived from CIX's open-source driver,
[cix_opensource__npu_driver](https://github.com/cixtech/cix_opensource__npu_driver), release
**6.2.0-1** (branch `cix_mainline_dev`, the "P1 KERNEL 7.0" release). CIX's history is kept as-is
up to that release; the commits after it are ours. The code for other NPU generations and other
SoCs is removed, and a set of fixes and additions sits on top (see below).

This project is not affiliated with CIX or Arm China.

> ⚠️ **Work in progress.** This is the driver we develop the NPU examples against, published as it
> stands. It is in daily use on one board and kernel (below), but its interface additions, defaults
> and kernel support may still change, and it has not been tested beyond that setup. Please report
> what you find in an [issue](https://github.com/Reonarudo/sky1-zhouyi-v3-driver/issues).

## Kernel support

| Kernel | Status |
| --- | --- |
| `7.0.0-41-cix` (CIX P1 kernel 7.0 BSP) | in daily use |
| `6.6.89-cix` (vendor 6.6 images) | builds, and DKMS-installs in CI; **not yet run on a 6.6 kernel** — reports welcome |

## Install

Download `cix-npu-driver-dkms_<version>_all.deb` from the
[Releases](https://github.com/Reonarudo/sky1-zhouyi-v3-driver/releases) page (or the `package`
artifact of a CI run). DKMS builds the module for every kernel whose headers are installed, so
install the headers for your running kernel first.

```sh
sudo apt install ./cix-npu-driver-dkms_<version>_all.deb
```

**If another `aipu` driver is already installed** (the vendor images ship one as DKMS module
`aipu/<version>`), remove it first so the two don't install the same `aipu.ko`:

```sh
dkms status aipu                     # list installed versions
dpkg -S /usr/src/aipu-*              # which package owns each one
sudo apt remove <that-package>       # or: sudo dkms remove aipu/<version> --all
```

Then reboot (or `sudo modprobe -r aipu && sudo modprobe aipu`) and check that the loaded module
is this one: `dkms status aipu` lists only this package's version, `modinfo -F filename aipu`
points into `updates/dkms/`, and `dmesg | grep -i aipu` shows the probe.

To go back to the vendor driver, remove `cix-npu-driver-dkms` and reinstall the vendor package.

## Build from source

The Debian package (needs `debhelper`, `dh-exec`, `dh-dkms`):

```sh
dpkg-buildpackage -us -uc -b         # writes ../cix-npu-driver-dkms_<version>_all.deb
```

Only the module, against the running kernel's headers (`/lib/modules/$(uname -r)/build`):

```sh
cd driver && make                    # writes driver/aipu.ko
make COMPASS_DRV_BTENVAR_KPATH=/path/to/linux-headers   # another kernel
```

## What differs from CIX 6.2.0-1

- **Zhouyi V3 on Sky1 only.** Android, other SoC backends, the V1 / V2 / V3_2 architecture
  backends and unused config knobs are removed. `CONFIG_COMPAT` dispatch is supported for
  fixed-layout ioctls and pointer-sized legacy queries. The two crash-dump ioctls return `-EINVAL`.
- **Hardening.** Probe and teardown unwind cleanly; `/dev/aipu` is created with mode `0660`
  (configure a udev rule such as `KERNEL=="aipu", GROUP="render", MODE="0660"` for non-root group
  access); `REQ_IO` writes are rejected (`-EPERM`) and global hardware controls (`ABORT_CMD_POOL`,
  `CONFIG_CLUSTERS`) require `CAP_SYS_ADMIN`; the hard-IRQ path no longer sleeps; ioctls validate
  their inputs; V3 uses an exclusive unmanaged IOMMU paging domain with domain-wide active-DMA
  exclusion; exported dma-bufs have a proper lifecycle; the command-pool interrupt mask is restored
  after runtime resume.
- **Job completion.** A job whose own completion interrupt was not seen is retired only once
  the command pool has drained (reported as exception rather than fabricated success).
- **Job deadline & mandatory recovery.** Optional submission deadlines (`job_deadline_s`) trigger
  hardware quiescence before retirement, while mandatory abort/orphan/coredump recovery and
  bounded input-fence timeouts remain active even when `job_deadline_s=0`.
- **Cache maintenance.** The cache ioctls operate on the pages' linear-map alias, the one that
  can hold stale lines; the per-completion whole-fd flush is gone (callers invalidate what
  they read).
- **Zero-copy weights & low-latency wait/fence UAPI.** New WBUF / SLOT ioctls plus combined
  `WAIT_STATUS`, `SUBMIT_WAIT`, and `SUBMIT_FENCE` (`sync_file` / `dma_fence`) ioctls (see below).
- **Faster lookups.** Buffer and TCB lookups use rb-trees instead of walking every buffer on
  each submit; IOVA allocation for ASIDs 1–3 is fixed.
- **Firmware-managed clocks (SCMI devfreq disabled).** NPU SCMI devfreq and performance-domain
  attachment are unconditionally disabled on both Device Tree and ACPI; the NPU runs at the
  clocks configured by firmware.
- **sysfs unbind is safe.** The driver's `bind` / `unbind` replace the driver core's: `unbind`
  refuses with `EBUSY` (and a kernel-log line) while an open `/dev/aipu`, one of its mappings or
  an exported dma-buf can still reach the driver, instead of freeing the state they use.

## Userspace interface

`driver/armchina-npu/include/armchina_aipu.h` is CIX 6.2.0's header (identical to CIX 6.0.1's)
plus eight additive ioctls. The package installs it as `/usr/include/misc/armchina_aipu.h`.

| Ioctl | Nr | Purpose |
| --- | --- | --- |
| `AIPU_IOCTL_WBUF_ALLOC` / `WBUF_FREE` | 30 / 31 | host memory for weights, in 2 MiB units outside the NPU window, `mmap()`ed write-combine, or read-only through the CPU's caches at the offset `\| AIPU_WBUF_MMAP_CACHED` (fill the buffer first) |
| `AIPU_IOCTL_SLOT_ALLOC` / `SLOT_FREE` | 32 / 33 | a 2 MiB-aligned, initially unmapped range of ASID 0's window |
| `AIPU_IOCTL_SLOT_MAP` | 34 | point a slot at a range of a weight buffer with SMMU block mappings, replacing a copy (a 411 MB layer: ~16 µs against ~40 ms) |
| `AIPU_IOCTL_WAIT_STATUS` | 35 | wait for and harvest completed job statuses in one ioctl (with optional bounded busy-poll) |
| `AIPU_IOCTL_SUBMIT_WAIT` | 36 | submit a job and wait for its completion status in one ioctl |
| `AIPU_IOCTL_SUBMIT_FENCE` | 37 | submit a job with optional `sync_file` `in_fence_fd` dependency and `out_fence_fd` completion fence |

⚠️ **Userspace built against the 5.11.x header will not work with this driver.** That header
(the driver on the vendor 6.6 images) has `asid_base[32]` in `struct aipu_cap`, so its
`AIPU_IOCTL_QUERY_CAP` encodes a different size and the call fails. Userspace built for CIX
6.0.1 or 6.2.0 is unaffected.

**Address layout** (CIX 6.2.0's, unchanged): four ASIDs, each a 4 GiB slot of which the lower
3 GiB is usable; ASID *n*'s NPU-view base is *n* × 4 GiB. Pointers inside a TCB are 32-bit
offsets from the ASID 0 base.

## Module parameters

| Parameter | Default | Meaning |
| --- | --- | --- |
| `job_deadline_s` | `30` | seconds before a running/deferred job triggers recovery (`0` disables optional running/deferred deadlines while mandatory recovery and 30 s fence-wait timeout stay active) |
| `pool_retain_us` | `0` | opt-in experimental microseconds to retain an idle V3 command pool via hrtimer and reuse via `RETAIN_DISPATCH` (`0` default disables retention and strictly uses stock destroy/create lifecycle; nonzero values require hardware validation) |
| `wbuf_force_small` | `0` | weight buffers always use 4 KiB pages (tests the fallback) |

## CI and releases

`.github/workflows/build.yml` builds the Debian package, then installs it in containers carrying
the CIX `6.6.89-cix` and `7.0.0` kernel headers (pinned by checksum) and has DKMS build the
module for each. Pushing a tag `v<package version>` (e.g. `v6.2.0-1+zv3.1`, matching
`debian/changelog`) publishes a release with the `.deb` attached.

## License

GPL-2.0 — see `driver/LICENSE.TXT`. Original code © Arm Technology (China) Co. Ltd. and Cix
Technology Group Co., Ltd.; changes © Leonardo Marques.
