// SPDX-License-Identifier: BSD-2-Clause-Patent
#include <IOKit/IOCPU.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

// Exact private entry from Darwin 23 arm/rtclock.h. Its full data header is
// not exported to IOKit; the IRQ path calls the real kernel implementation.
extern "C" void rtclock_intr (unsigned int);
// Kernel-internal entries used for secondary CPU startup (Darwin 23 osfmk).
extern "C" vm_offset_t ml_static_vtop (vm_offset_t);
extern "C" char LowResetVectorBase[], LowResetVectorEnd[], ResetHandlerData[], const_boot_args[];
extern "C" kern_return_t processor_start (processor_t);
extern "C" kern_return_t kernel_thread_start (void (*) (void *, wait_result_t), void *, thread_t *);
extern "C" void thread_deallocate (thread_t);
extern "C" thread_t current_thread (void);
extern "C" kern_return_t thread_terminate (thread_t);

extern "C" {
volatile uint32_t armcpu_registered = 0;
volatile uint32_t armcpu_gic_ready = 0;
volatile uint64_t armcpu_timer_interrupts = 0;
volatile uint32_t armcpu_timer_intid = 27;   // boot-arg armcpu-timer-intid: PPI that carries the EL1 virtual timer
volatile uint64_t armcpu_ipi_interrupts = 0;
volatile uint64_t armcpu_ipi_sent = 0;       // SGIs the kernel asked ArmCpu::signalCPU to send
volatile uint64_t armcpu_ipi_selftest_sent = 0;
// Boot core's own GIC registers read back once after enabling (own frame, the same one just written).
// GICv3: 0 IGROUPR0, 1 ISENABLER0, 2 GICD_CTLR, 3 GICD_TYPER, 4 IGRPMODR0, 5 ICC_PMR_EL1, 6 ICC_IGRPEN1_EL1, 7 ICC_SRE_EL1.
// GICv2: 0 IGROUPR0, 1 ISENABLER0, 2 GICD_CTLR, 3 GICD_TYPER, 4 ICFGR0, 5 GICC_PMR, 6 GICC_CTLR, 7 GICC_IIDR.
volatile uint32_t armcpu_gic_boot[8];
volatile uint32_t armcpu_core_timer[8], armcpu_core_sgi[8];   // per logical core: architectural timer interrupts and SGI 0 taken
volatile uint32_t armcpu_core_mhz[8];   // S5z34: per logical core effective clock from PMCCNTR_EL0 vs CNTVCT_EL0
// S5z36: post-write clock. gta4l_cpufreq_init() sets armcpu_clock_rearm after
// it programs the qcom,cpufreq-hw performance state; the first architectural
// timer interrupt each core takes afterwards records its effective clock in
// armcpu_core_mhz2, so the A73 cluster is measured while it runs the
// requested row rather than at initCPU (before the write).
volatile uint32_t armcpu_clock_rearm = 0;
volatile uint32_t armcpu_clock_rearm_mask = 0;   // bit per core that already sampled
volatile uint32_t armcpu_core_mhz2[8];
// Live boot-CPU redistributor masks, captured on demand for the panic summary.
volatile uint32_t armcpu_gic_sample_enable = 0, armcpu_gic_sample_pending = 0, armcpu_gic_sample_active = 0;
volatile uint32_t armcpu_spi_ipi_base = 1008; // boot-arg armcpu-spi-ipi-base: base INTID for software-pended SPI IPIs (default 1008)
volatile uint32_t armcpu_sgi_probe_g1 = 0;    // boot-CPU NS Group-1 SGI 0 self-probe result (1 = SGI 0 arrived)
static uintptr_t gBootSgiFrame = 0;         // boot CPU's GICv3 redistributor SGI frame, for the live GIC sample
static bool gSpiIpi = false;                // boot-arg armcpu-spi-ipi=1: IPIs are software-pended SPIs 1008+core routed to that core (ICC_SGI1R_EL1 generates nothing on this board)
static bool gSelfIpi = false;               // boot-arg armcpu-self-ipi=1: every core sends itself SGI 0 from initCPU
volatile uint32_t armcpu_irq_phase = 0,armcpu_irq_id = 1023;
volatile uint32_t armcpu_quiesce_calls = 0,armcpu_halt_calls = 0;
// Secondary-CPU bring-up evidence (sheng-smp=1). Step values: 1 nub started, 2 registered, 3 start thread running,
// 4 PSCI CPU_ON issued, 5 entered initCPU on the new core, 6 GIC redistributor ready, 7 running.
volatile uint32_t armcpu_smp_requested = 0, armcpu_smp_running = 0, armcpu_smp_conduit = 0;
volatile uint32_t armcpu_smp_step[8], armcpu_smp_mpidr[8], armcpu_smp_seen_mpidr[8], armcpu_smp_fail[8], armcpu_boot_mpidr = 0;
// System registers seen on each secondary core at initCPU entry: CurrentEL, SCTLR_EL1, TCR_EL1, MAIR_EL1 (low words), MIDR_EL1.
volatile uint32_t armcpu_smp_sys[8][5], armcpu_boot_sys[5];
volatile int32_t armcpu_smp_psci_rc[8];
}

#define ARMCPU_SMP_SLOTS 8

class ArmCpu : public IOCPU {
  OSDeclareDefaultStructors (ArmCpu)
  OSSharedPtr<IOMemoryMap> distributor;
  OSSharedPtr<IOMemoryMap> redistributors;
  OSSharedPtr<IOMemoryMap> cpuInterface;
  IOCPUInterruptController *controller = nullptr;
  const OSSymbol *cpuName = nullptr;
  uintptr_t dist = 0;
  uintptr_t redist = 0;
  uint64_t affinity = 0;
  uintptr_t redistBase = 0;
  uint64_t redistSize = 0;
  bool skipGic = false;
  bool diagnosePower = false;
  bool secondary = false;
  uint32_t logicalId = 0;
  bool mapGic (void);
  bool initDistributor (void);
  bool wakeRedistributor (bool local);
  bool finishSecondary (void);
  static void drainPending (void);
  bool prepareGic (void);
  void startSecondary (void);
  static void startThread (void *argument, wait_result_t);
  void enableGic (void);
  void interrupt (void);
  static void dispatch (void *target, void *, void *, int);
public:
  IOService *probe (IOService *provider, SInt32 *score) override;
  bool start (IOService *provider) override;
  void initCPU (bool boot) override;
  void quiesceCPU (void) override;
  void haltCPU (void) override;
  kern_return_t startCPU (vm_offset_t, vm_offset_t) override;
  void signalCPU (IOCPU *target) override;
  uint64_t signalTarget (void) const { return affinity; }
  void enableCPUTimeBase (bool enabled) override;
  const OSSymbol *getCPUName (void) override;
};

OSDefineMetaClassAndStructors (ArmCpu, IOCPU)

// Redistributor ISENABLER0: SGIs 0..15 (only SGI 0 is used by the kernel; the others let the self-SGI probe tell which INTIDs the GIC accepts) and the selected timer PPI.
static uint32_t sgiPpiEnable (void)
{
  return 0xffffU | (1U << (armcpu_timer_intid & 31U));
}

static volatile uint32_t gSpiIpiLock = 0;

static uint32_t read32 (uintptr_t base, unsigned offset)
{
  return *reinterpret_cast<volatile uint32_t *>(base + offset);
}

static void write32 (uintptr_t base, unsigned offset, uint32_t value)
{
  *reinterpret_cast<volatile uint32_t *>(base + offset) = value;
}

// Distributor side of the software IPI of logical core `core`: group 1, edge-triggered, priority 0x80, routed to affinity `aff`, enabled.
static void spiIpiConfigure (uintptr_t dist, uint32_t core, uint64_t aff)
{
  const uint32_t id = armcpu_spi_ipi_base + core;
  while (__atomic_exchange_n (&gSpiIpiLock, 1U, __ATOMIC_ACQUIRE) != 0) {}
  write32 (dist, 0x80 + (id / 32) * 4, read32 (dist, 0x80 + (id / 32) * 4) | (1U << (id % 32)));
  write32 (dist, 0xc00 + (id / 16) * 4, read32 (dist, 0xc00 + (id / 16) * 4) | (2U << ((id % 16) * 2)));
  write32 (dist, 0x400 + (id / 4) * 4, 0x80808080);
  *reinterpret_cast<volatile uint64_t *>(dist + 0x6000 + 8ULL * id) = aff & 0xff00ffffffULL;
  __asm__ volatile ("dsb sy" ::: "memory");
  write32 (dist, 0x100 + (id / 32) * 4, 1U << (id % 32));
  __asm__ volatile ("dsb sy" ::: "memory");
  __atomic_store_n (&gSpiIpiLock, 0U, __ATOMIC_RELEASE);
}

static void spiIpiSend (uintptr_t dist, uint32_t core)
{
  const uint32_t id = armcpu_spi_ipi_base + core;
  __asm__ volatile ("dsb ishst" ::: "memory");
  write32 (dist, 0x200 + (id / 32) * 4, 1U << (id % 32));
  __asm__ volatile ("dsb sy" ::: "memory");
}

// NS Group-1-only boot-CPU SGI 0 self-probe (no Group-0 / EL3 register access).
static uint32_t probeBootSgi1 (void)
{
  uint64_t mpidr, daif, v;
  __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
  if ((mpidr & 0xff) >= 16) { return 0; }
  __asm__ volatile ("mrs %0, daif\n\tmsr daifset, #2\n\tisb" : "=r" (daif) :: "memory");
  const uint64_t sgi = ((mpidr & 0xff00000000ULL) << 16) | ((mpidr & 0xff0000) << 16) |
                       ((mpidr & 0xff00) << 8) | (1ULL << (mpidr & 0xff));
  __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
  uint64_t h = 1023;
  for (unsigned polls = 0; polls < 400; polls++) {
    __asm__ volatile ("mrs %0, icc_hppir1_el1" : "=r" (h));
    if ((h & 0xffffff) == 0) { break; }
    __asm__ volatile ("isb" ::: "memory");
  }
  uint32_t hit = 0;
  if ((h & 0xffffff) == 0) {
    hit = 1;
    __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (v));
    __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (v) : "memory");
  }
  __asm__ volatile ("msr daif, %0\n\tisb" :: "r" (daif) : "memory");
  return hit;
}

static uint64_t counter (void)
{
  uint64_t value;
  __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r" (value));
  return value;
}

static bool waitClear (uintptr_t base, unsigned offset, uint32_t mask)
{
  uint64_t frequency;
  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (frequency));
  uint64_t started = counter ();
  while ((read32 (base, offset) & mask) != 0) {
    if (counter () - started > frequency / 10) {
      return false;
    }
  }
  return true;
}

// GIC state shared by all CPU nubs. On GICv3 the boot CPU maps the distributor and redistributor frames; a secondary
// core only needs the virtual addresses and its own redistributor frame. On GICv2 the distributor and the banked CPU
// interface are mapped instead; only the boot CPU is supported there.
static OSSharedPtr<IOMemoryMap> gDistMap, gRedistMap, gCpuMap;
static uintptr_t gDist = 0, gFrames = 0, gCpu = 0;
static uint64_t gFramesSize = 0;
static bool gGicV2 = false;
static uint32_t gGicV2Interrupts = 0;   // 32 * (GICD_TYPER.ITLinesNumber + 1), capped at 1020
static uint32_t gGicV2TargetMask = 0;   // banked GICD_ITARGETSR0: one bit per CPU interface
static IOCPUInterruptController *gController = nullptr;
static volatile uint32_t gGicShared = 0;
static uint64_t gRedistStride = 0; // DT redistributor-stride; 0 = infer from GICR_TYPER.VLPIS
volatile uint32_t armcpu_gic_stride = 0, armcpu_gic_typer_probe[2];
static bool gSmpWanted = false;
// Secondary nubs never wait for the boot CPU (IOSleep needs the timer that only the boot nub enables): they queue here and
// the boot nub, or a late secondary once the boot CPU is registered, finishes them.
static class ArmCpu *volatile gPending[ARMCPU_SMP_SLOTS];
static volatile uint32_t gBootRegistered = 0;
static bool gRemoteGic = false; // sheng-smp-gic=1: the boot CPU prepares a new core's redistributor before CPU_ON

// Shared peripheral interrupts (SPIs, INTID 32..1019). A driver attaches a handler for one INTID; on GICv3 the line is
// set to Group 1 non-secure, priority 0xa0, the given trigger and routed to the boot CPU (GICD_IROUTER). On GICv2 the
// firmware-owned group is kept, priority and trigger are set, and GICD_ITARGETSR routes it to the boot CPU interface.
// The handler runs in the primary interrupt context, before the EOI, and must clear a level source.
// An SPI without a handler is counted and disabled instead of being acknowledged forever.
#define ARMCPU_SPI_SLOTS 16
struct ArmCpuSpi {uint32_t id; void (*handler) (void *); void *context; volatile uint64_t count;};
static ArmCpuSpi gSpi[ARMCPU_SPI_SLOTS];
static volatile uint32_t gSpiUsed = 0;
static uint64_t gBootAffinity = 0;
extern "C" {
volatile uint64_t armcpu_spi_unhandled = 0;
volatile uint32_t armcpu_spi_unhandled_id = 0;
}

IOService *ArmCpu::probe (IOService *provider, SInt32 *score)
{
  OSData *type = OSDynamicCast (OSData, provider->getProperty ("device_type"));
  OSData *reg = OSDynamicCast (OSData, provider->getProperty ("reg"));
  uint32_t id;
  if ((type == nullptr) || (type->getLength () != 4) ||
      (memcmp (type->getBytesNoCopy (), "cpu", 4) != 0) ||
      (reg == nullptr) || (reg->getLength () < sizeof (id))) {
    return nullptr;
  }
  memcpy (&id, reg->getBytesNoCopy (), sizeof (id));
  if (ml_get_cpu_number (id) != ml_get_boot_cpu_number ()) {
    unsigned smp = 0;
    PE_parse_boot_argn ("sheng-smp", &smp, sizeof (smp));
    if (smp == 0 || ml_get_cpu_number (id) < 0 || ml_get_cpu_number (id) >= ARMCPU_SMP_SLOTS) {
      return nullptr; // Secondary startup is opt-in (sheng-smp=1).
    }
  }
  return IOCPU::probe (provider, score);
}

// Match the first NUL-terminated entry of the DT compatible property. A list
// such as "arm,gic-400\0arm,cortex-a15-gic\0" is valid as long as the first
// entry is one we understand.
static bool gicCompatible (OSData *compatible, const char *name, size_t length)
{
  return (compatible != nullptr) && (compatible->getLength () >= length) &&
         (memcmp (compatible->getBytesNoCopy (), name, length) == 0);
}

bool ArmCpu::mapGic (void)
{
  IORegistryEntry *soc = IORegistryEntry::fromPath ("/arm-io", gIODTPlane);
  IORegistryEntry *gic = IORegistryEntry::fromPath ("/arm-io/intc", gIODTPlane);
  if ((soc == nullptr) || (gic == nullptr)) {
    if (soc != nullptr) { soc->release (); }
    if (gic != nullptr) { gic->release (); }
    return false;
  }
  OSData *ranges = OSDynamicCast (OSData, soc->getProperty ("ranges"));
  OSData *reg = OSDynamicCast (OSData, gic->getProperty ("reg"));
  OSData *compatible = OSDynamicCast (OSData, gic->getProperty ("compatible"));
  uint64_t bus[3] = {0, 0, ~0ULL};
  uint64_t regions[8];
  const bool gicV3 = gicCompatible (compatible, "arm,gic-v3", sizeof ("arm,gic-v3"));
  const bool gicV2 = gicCompatible (compatible, "arm,gic-400", sizeof ("arm,gic-400")) ||
                     gicCompatible (compatible, "arm,cortex-a15-gic", sizeof ("arm,cortex-a15-gic"));
  // An absent or empty ranges property means the bus is 1:1. The UniXNU ADT
  // builder synthesises one 24-byte range for /arm-io and makes each child
  // reg value relative to that base, so the translated path is the normal
  // one; the identity branch covers a tree that supplies no range at all.
  const bool identityRanges = (ranges == nullptr) || (ranges->getLength () == 0);
  const bool validRanges = identityRanges || (ranges->getLength () == sizeof (bus));
  // GICv3 usually describes a distributor and one redistributor region. GICv2
  // describes the distributor, CPU interface, virtual interface control and
  // virtual CPU interface, so the board tree has four reg entries. Only the
  // first two are needed here; the virtual-interface window belongs to a
  // hypervisor and must not be mapped by the kernel.
  const size_t regionBytes = reg != nullptr ? reg->getLength () : 0;
  bool valid = validRanges &&
               (regionBytes == 4 * sizeof (uint64_t) || regionBytes == 8 * sizeof (uint64_t)) &&
               (gicV3 || gicV2);
  if (valid) {
    if (!identityRanges) { memcpy (bus, ranges->getBytesNoCopy (), sizeof (bus)); }
    memcpy (regions, reg->getBytesNoCopy (), regionBytes);
  }
  OSData *strideProperty = OSDynamicCast (OSData, gic->getProperty ("redistributor-stride"));
  if (strideProperty != nullptr && strideProperty->getLength () == sizeof (uint64_t)) {
    memcpy (&gRedistStride, strideProperty->getBytesNoCopy (), sizeof (uint64_t));
    if (gRedistStride != 0x20000 && gRedistStride != 0x30000 && gRedistStride != 0x40000) { gRedistStride = 0; }
  }
  armcpu_gic_stride = static_cast<uint32_t> (gRedistStride);
  soc->release ();
  gic->release ();
  if (!valid ||
      (gicV3 && ((regions[1] < 0x10000) || (regions[3] < 0x20000))) ||
      (gicV2 && ((regions[1] < 0x1000) || (regions[3] < 0x1000)))) {
    return false;
  }
  if (!identityRanges) {
    for (unsigned index = 0; index < 4; index += 2) {
      if ((regions[index] < bus[0]) || (regions[index] - bus[0] > bus[2]) ||
          (regions[index + 1] > bus[2] - (regions[index] - bus[0])) ||
          (bus[1] + regions[index] - bus[0] < bus[1])) {
        return false;
      }
    }
  }
  const uint64_t distPhysical = identityRanges ? regions[0] : bus[1] + regions[0] - bus[0];
  const uint64_t secondPhysical = identityRanges ? regions[2] : bus[1] + regions[2] - bus[0];
  OSSharedPtr<IOMemoryDescriptor> distMemory (IOMemoryDescriptor::withPhysicalAddress (
      distPhysical, regions[1], kIODirectionInOut), OSNoRetain);
  OSSharedPtr<IOMemoryDescriptor> secondMemory (IOMemoryDescriptor::withPhysicalAddress (
      secondPhysical, regions[3], kIODirectionInOut), OSNoRetain);
  if (!distMemory || !secondMemory) {
    return false;
  }
  distributor = OSSharedPtr<IOMemoryMap> (distMemory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
  if (!distributor) {
    return false;
  }
  dist = static_cast<uintptr_t> (distributor->getVirtualAddress ());
  if (gicV3) {
    redistributors = OSSharedPtr<IOMemoryMap> (secondMemory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    if (!redistributors || ((read32 (dist, 0xffe8) >> 4) & 15) != 3) {
      return false;
    }
    redistBase = static_cast<uintptr_t> (redistributors->getVirtualAddress ());
    redistSize = regions[3];
    gRedistMap = redistributors;
    gFrames = redistBase;
    gFramesSize = redistSize;
    gGicV2 = false;
  } else {
    cpuInterface = OSSharedPtr<IOMemoryMap> (secondMemory->map (kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    if (!cpuInterface) {
      return false;
    }
    gCpu = static_cast<uintptr_t> (cpuInterface->getVirtualAddress ());
    gCpuMap = cpuInterface;
    gFrames = 0;
    gFramesSize = 0;
    gGicV2 = true;
  }
  gDistMap = distributor;
  gDist = dist;
  return true;
}

bool ArmCpu::initDistributor (void)
{
  if (gGicV2) {
    // GICv2 has no RWP bit. Mirror the UEFI GICv2 driver: disable every
    // source, set priority 0x80, route SPIs to the boot CPU and enable the
    // distributor. PPI 27 and SGI 0 are enabled in enableGic().
    write32 (dist, 0, 0);
    __asm__ volatile ("dsb sy" ::: "memory");
    unsigned interrupts = ((read32 (dist, 4) & 31) + 1) * 32;
    if (interrupts > 1020) { interrupts = 1020; }
    gGicV2Interrupts = interrupts;
    for (unsigned id = 0; id < interrupts; id += 32) {
      write32 (dist, 0x180 + id / 8, 0xffffffff);
    }
    for (unsigned id = 0; id < interrupts; id += 4) {
      write32 (dist, 0x400 + id, 0x80808080);
    }
    // Do not program GICD_IGROUPR: the firmware (and Mu's GICv2 driver) owns
    // the secure/Group 0/Group 1 split, and changing it breaks delivery on a
    // single-security-state GIC such as QEMU's GIC-400 model.
    // GICD_ITARGETSR0 is banked and describes this CPU interface. Keep the
    // 8-bit CPU mask, then repeat it in each 32-bit SPI target register.
    uint32_t targets = read32 (dist, 0x800);
    targets |= targets >> 16;
    targets |= targets >> 8;
    targets &= 0xff;
    if (targets == 0) { targets = 1; }
    gGicV2TargetMask = targets;
    const uint32_t repeated = targets * 0x01010101U;
    for (unsigned id = 32; id < interrupts; id += 4) {
      write32 (dist, 0x800 + id, repeated);
    }
    write32 (dist, 0, 1U);
    __asm__ volatile ("dsb sy" ::: "memory");
    return true;
  }
  uint32_t ctl = read32 (dist, 0);
  write32 (dist, 0, ctl & ~3U);
  if (!waitClear (dist, 0, 1U << 31)) { return false; }
  write32 (dist, 0, (ctl & ~3U) | 16U);
  if (!waitClear (dist, 0, 1U << 31)) { return false; }
  unsigned interrupts = ((read32 (dist, 4) & 31) + 1) * 32;
  for (unsigned id = 32; id < interrupts && id < 1020; id += 32) {
    write32 (dist, 0x180 + id / 8, 0xffffffff);
  }
  return true;
}

// Runs on the core whose redistributor is configured: the frame is selected by that core's own MPIDR affinity.
bool ArmCpu::wakeRedistributor (bool local)
{
  if (gGicV2) { return true; }   // GICv2 has no redistributor; the banked GICC is used instead.
  uintptr_t frames = redistBase;
  // local: this core finds its own frame from MPIDR. Remote: the boot CPU prepares a not-yet-started core's frame
  // from the DT affinity, so the new core never needs GIC MMIO of its own.
  if (local) { __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (affinity)); }
  uint32_t target = static_cast<uint32_t> ((affinity & 0xffffff) | ((affinity >> 8) & 0xff000000));
  redist = 0;
  for (uint64_t offset = 0; offset + 0x20000 <= redistSize;) {
    armcpu_gic_typer_probe[0] = static_cast<uint32_t> (offset);
    uint64_t typer = *reinterpret_cast<volatile uint64_t *> (frames + offset + 8);
    armcpu_gic_typer_probe[1] = static_cast<uint32_t> (typer);
    if (static_cast<uint32_t> (typer >> 32) == target) {
      redist = frames + offset;
      break;
    }
    if ((typer & 16) != 0) { break; }
    offset += gRedistStride != 0 ? gRedistStride : ((typer & 2) != 0 ? 0x40000 : 0x20000);
  }
  if (redist == 0) { return false; }
  write32 (redist, 0x14, read32 (redist, 0x14) & ~2U);
  if (!waitClear (redist, 0x14, 4)) { return false; }
  uintptr_t sgi = redist + 0x10000;
  write32 (sgi, 0x180, 0xffffffff);
  write32 (sgi, 0x80, 0xffffffff);
  write32 (sgi, 0xd00, 0);
  write32 (sgi, 0x280, 0xffffffff);
  for (unsigned offset = 0x400; offset < 0x420; offset += 4) {
    write32 (sgi, offset, 0x80808080);
  }
  if (!local) { write32 (sgi, 0x100, sgiPpiEnable ()); }
  __asm__ volatile ("dsb sy" ::: "memory");
  return waitClear (redist, 0, 8);
}

bool ArmCpu::prepareGic (void)
{
  if (!mapGic () || !initDistributor ()) { return false; }
  if (!gGicV2 && !wakeRedistributor (true)) { return false; }
  gGicShared = 1;
  return true;
}

void ArmCpu::enableGic (void)
{
  if (gGicV2) {
    if (gCpu == 0) { panic ("ArmCpu: GICv2 CPU interface unavailable"); }
    if (!secondary) {
      __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (affinity));
      gBootAffinity = affinity & 0xff00ffffffULL;
    }
    // GICv2 CPU interface: priority mask 0xff, binary point 7 (no preemption),
    // then enable the interface. This mirrors the values used by the UEFI GICv2
    // driver that handed the controller to the kernel.
    write32 (gCpu, 0x04, 0xff);
    write32 (gCpu, 0x08, 0x7);
    write32 (gCpu, 0x00, 0x1);
    // Selected timer PPI (default 27): level-sensitive, priority 0x80. Leave
    // the group as the firmware configured it, as Mu's GICv2 driver does.
    const uint32_t timer = armcpu_timer_intid & 31U;
    *reinterpret_cast<volatile uint8_t *> (dist + 0x400 + timer) = 0x80;
    const unsigned cfg = 0xc00 + (timer / 16) * 4, shift = (timer % 16) * 2;
    write32 (dist, cfg, read32 (dist, cfg) & ~(3U << shift));
    const uint32_t enable = (1U << timer) | 1U;   // timer PPI and SGI 0
    write32 (dist, 0x100, read32 (dist, 0x100) | enable);
    write32 (dist, 0, 1U);
    __asm__ volatile ("dsb sy\n\tisb" ::: "memory");
    if (!secondary) {
      armcpu_gic_boot[0] = read32 (dist, 0x80);
      armcpu_gic_boot[1] = read32 (dist, 0x100);
      armcpu_gic_boot[2] = read32 (dist, 0);
      armcpu_gic_boot[3] = read32 (dist, 4);
      armcpu_gic_boot[4] = read32 (dist, 0xc00);
      armcpu_gic_boot[5] = read32 (gCpu, 0x04);
      armcpu_gic_boot[6] = read32 (gCpu, 0x00);
      armcpu_gic_boot[7] = read32 (gCpu, 0xfc);
    }
    armcpu_gic_ready = 1;
    return;
  }
  uint64_t value;
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (value));
  value |= 1;
  __asm__ volatile ("msr icc_sre_el1, %0\n\tisb" :: "r" (value) : "memory");
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (value));
  if ((value & 1) == 0) { panic ("ArmCpu: GICv3 system register interface unavailable"); }
  __asm__ volatile ("mrs %0, icc_ctlr_el1" : "=r" (value));
  value &= ~2ULL; // EOImode 0: EOIR also deactivates the interrupt.
  __asm__ volatile ("msr icc_ctlr_el1, %0" :: "r" (value) : "memory");
  value = 0xff;
  __asm__ volatile ("msr icc_pmr_el1, %0" :: "r" (value) : "memory");
  value = 0;
  __asm__ volatile ("msr icc_bpr1_el1, %0" :: "r" (value) : "memory");
  if (!secondary) { gBootAffinity = affinity & 0xff00ffffffULL; gBootSgiFrame = redist + 0x10000; }
  if (!secondary || !gRemoteGic) {
    write32 (redist + 0x10000, 0x100, sgiPpiEnable ());
    write32 (dist, 0, read32 (dist, 0) | 0x12U);
  }
  value = 1;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
  if (!secondary) {
    uint64_t pmr, ig, sre;
    __asm__ volatile ("mrs %0, icc_pmr_el1" : "=r" (pmr));
    __asm__ volatile ("mrs %0, icc_igrpen1_el1" : "=r" (ig));
    __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (sre));
    armcpu_gic_boot[0] = read32 (redist + 0x10000, 0x80);
    armcpu_gic_boot[1] = read32 (redist + 0x10000, 0x100);
    armcpu_gic_boot[2] = read32 (dist, 0);
    armcpu_gic_boot[3] = read32 (dist, 4);
    armcpu_gic_boot[4] = read32 (redist + 0x10000, 0xd00);
    armcpu_gic_boot[5] = static_cast<uint32_t> (pmr);
    armcpu_gic_boot[6] = static_cast<uint32_t> (ig);
    armcpu_gic_boot[7] = static_cast<uint32_t> (sre);
  }
  armcpu_gic_ready = 1;
}

// On-demand live read of the boot CPU's GICv3 SGI frame for the panic summary.
// Safe to call from any context; a GICv2 board leaves the sample at zero.
extern "C" void
armcpu_gic_sample (void)
{
  if (gBootSgiFrame != 0) {
    armcpu_gic_sample_enable = read32 (gBootSgiFrame, 0x100);
    armcpu_gic_sample_pending = read32 (gBootSgiFrame, 0x200);
    armcpu_gic_sample_active = read32 (gBootSgiFrame, 0x300);
  }
}


bool ArmCpu::start (IOService *provider)
{
  unsigned skip = 0;
  PE_parse_boot_argn ("armcpu-skip-gic", &skip, sizeof (skip));
  skipGic = skip != 0;
  unsigned selfIpi = 0;
  PE_parse_boot_argn ("armcpu-self-ipi", &selfIpi, sizeof (selfIpi));
  gSelfIpi = selfIpi == 1;
  unsigned spiIpi = 0;
  PE_parse_boot_argn ("armcpu-spi-ipi", &spiIpi, sizeof (spiIpi));
  gSpiIpi = spiIpi == 1;
  unsigned spiIpiBase = 0;
  PE_parse_boot_argn ("armcpu-spi-ipi-base", &spiIpiBase, sizeof (spiIpiBase));
  if ((spiIpiBase >= 32U) && (spiIpiBase <= 1012U)) { armcpu_spi_ipi_base = spiIpiBase; }
  // The EL1 virtual timer PPI differs by SoC (Apple 27, SM6115 DT PPI 3 = 19).
  // Keep 27 unless a valid PPI (16..31) is supplied.
  unsigned timerIntid = 0;
  PE_parse_boot_argn ("armcpu-timer-intid", &timerIntid, sizeof (timerIntid));
  if ((timerIntid >= 16U) && (timerIntid <= 31U)) { armcpu_timer_intid = timerIntid; }
  unsigned diagnostic = 0;
  PE_parse_boot_argn("armcpu-diagnostics", &diagnostic, sizeof(diagnostic));
  diagnosePower=diagnostic==1;
  uint32_t physical;
  OSData *reg = OSDynamicCast (OSData, provider->getProperty ("reg"));
  memcpy (&physical, reg->getBytesNoCopy (), sizeof (physical));
  logicalId = static_cast<uint32_t> (ml_get_cpu_number (physical));
  secondary = logicalId != static_cast<uint32_t> (ml_get_boot_cpu_number ());
  if (secondary) {
    if (!IOCPU::start (provider)) { return false; }
    armcpu_smp_step[logicalId] = 1;
    affinity = physical;
    armcpu_smp_mpidr[logicalId] = physical;
    cpuName = OSSymbol::withCStringNoCopy ("ARM architectural secondary CPU");
    if (cpuName == nullptr) { return false; }
    retain ();
    __atomic_store_n (&gPending[logicalId], this, __ATOMIC_RELEASE);
    if (gBootRegistered != 0) { drainPending (); }
    return true;
  } else {
    uint64_t bootMpidr;
    __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (bootMpidr));
    armcpu_boot_mpidr = static_cast<uint32_t> (bootMpidr);
    if ((!skipGic && !prepareGic ()) || !IOCPU::start (provider)) { return false; }
  }
  cpuName = OSSymbol::withCStringNoCopy ("ARM architectural boot CPU");
  if (cpuName == nullptr) { return false; }
  ml_processor_info_t info = {};
  info.cpu_id = this;
  info.phys_id = physical;
  info.log_id = logicalId;
  info.cluster_id = static_cast<uint32_t> (ml_get_cluster_number (physical));
  info.cluster_type = ml_get_boot_cluster_type ();
  perfmon_interrupt_handler_func pmi = nullptr;
  kern_return_t status = ml_processor_register (&info, &machProcessor, &ipi_handler, &pmi);
  if (status != KERN_SUCCESS) { panic ("ArmCpu: CPU %u registration failed: %d", logicalId, status); }
  setCPUNumber (info.log_id);
  armcpu_registered = 1;
  unsigned smp = 0;
  PE_parse_boot_argn ("sheng-smp", &smp, sizeof (smp));
  gSmpWanted = smp != 0;
  unsigned remote = 0;
  PE_parse_boot_argn ("sheng-smp-gic", &remote, sizeof (remote));
  gRemoteGic = remote != 0;
  armcpu_smp_requested = gSmpWanted ? 1 : 0;
  unsigned cpuCount = static_cast<unsigned> (ml_get_max_cpu_number ()) + 1;
  controller = new IOCPUInterruptController;
  if ((controller == nullptr) || (controller->initCPUInterruptController (cpuCount, 1) != kIOReturnSuccess)) {
    panic ("ArmCpu: CPU interrupt controller allocation failed");
  }
  controller->registerCPUInterruptController ();
  controller->enableCPUInterrupt (this);
  if (controller->registerInterrupt (provider, logicalId, this, &ArmCpu::dispatch, nullptr) != kIOReturnSuccess) {
    panic ("ArmCpu: CPU IRQ action registration failed");
  }
  gController = controller;
  (void)gController;   // keep the nub referenced; the CPU interrupt controller owns the dispatch
  initCPU (true);
  registerService ();
  __atomic_store_n (&gBootRegistered, 1U, __ATOMIC_RELEASE);
  drainPending ();
  return true;
}

void ArmCpu::drainPending (void)
{
  for (unsigned id = 1; id < ARMCPU_SMP_SLOTS; id++) {
    ArmCpu *cpu = __atomic_exchange_n (&gPending[id], static_cast<ArmCpu *> (nullptr), __ATOMIC_ACQ_REL);
    if (cpu != nullptr) { cpu->finishSecondary (); }
  }
}

bool ArmCpu::finishSecondary (void)
{
  if (gGicV2) { armcpu_smp_fail[logicalId] = 5; return false; }   // GICv2 secondary bring-up is not implemented.
  dist = gDist;
  redistBase = gFrames;
  redistSize = gFramesSize;
  if (gRemoteGic && !wakeRedistributor (false)) { armcpu_smp_fail[logicalId] = 3; return false; }
  ml_processor_info_t info = {};
  info.cpu_id = this;
  info.phys_id = static_cast<uint32_t> (affinity);
  info.log_id = logicalId;
  info.cluster_id = static_cast<uint32_t> (ml_get_cluster_number (static_cast<uint32_t> (affinity)));
  info.cluster_type = ml_get_boot_cluster_type ();
  perfmon_interrupt_handler_func pmi = nullptr;
  kern_return_t status = ml_processor_register (&info, &machProcessor, &ipi_handler, &pmi);
  if (status != KERN_SUCCESS) { armcpu_smp_fail[logicalId] = 4; return false; }
  setCPUNumber (info.log_id);
  armcpu_smp_step[logicalId] = 2;
  setCPUState (kIOCPUStateUninitalized);
  registerService ();
  startSecondary ();
  return true;
}

// PSCI conduit comes from the /psci node of the device tree ("smc" or "hvc"); no default is assumed.
static bool psciConduit (bool *hvc)
{
  IORegistryEntry *psci = IORegistryEntry::fromPath ("/psci", gIODTPlane);
  if (psci == nullptr) { return false; }
  OSData *method = OSDynamicCast (OSData, psci->getProperty ("method"));
  bool ok = false;
  if (method != nullptr && method->getLength () == 4 && memcmp (method->getBytesNoCopy (), "smc", 4) == 0) {
    *hvc = false; ok = true;
  } else if (method != nullptr && method->getLength () == 4 && memcmp (method->getBytesNoCopy (), "hvc", 4) == 0) {
    *hvc = true; ok = true;
  }
  psci->release ();
  return ok;
}

static int64_t psciCall (bool hvc, uint64_t function, uint64_t a, uint64_t b, uint64_t c)
{
  register uint64_t x0 __asm__ ("x0") = function;
  register uint64_t x1 __asm__ ("x1") = a;
  register uint64_t x2 __asm__ ("x2") = b;
  register uint64_t x3 __asm__ ("x3") = c;
  if (hvc) {
    __asm__ volatile ("hvc #0" : "+r" (x0) : "r" (x1), "r" (x2), "r" (x3) : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  } else {
    __asm__ volatile ("smc #0" : "+r" (x0) : "r" (x1), "r" (x2), "r" (x3) : "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
  }
  return static_cast<int64_t> (x0);
}

void ArmCpu::startThread (void *argument, wait_result_t)
{
  ArmCpu *self = static_cast<ArmCpu *> (argument);
  armcpu_smp_step[self->logicalId] = 3;
  // Blocks until the new core reaches the scheduler; a core that never arrives only stalls this helper thread.
  processor_start (self->machProcessor);
  thread_terminate (current_thread ());
}

void ArmCpu::startSecondary (void)
{
  thread_t thread;
  if (kernel_thread_start (&ArmCpu::startThread, this, &thread) != KERN_SUCCESS) {
    armcpu_smp_psci_rc[logicalId] = -1000;
    return;
  }
  thread_deallocate (thread);
}

// S5z34: effective per-core clock. PMCCNTR_EL0 counts core cycles while
// CNTVCT_EL0 counts the 19.2 MHz timebase, so one ~1 ms window gives the
// frequency the boot environment actually left the core at. Opt-in with
// armcpu-clock-probe=1; a core that cannot enable the cycle counter records 0.
// Reading PMCCNTR_EL0 with the counter disabled returns zero on ARMv8, so this
// cannot fault for a counter that firmware locked.
static void measureCoreClockInto (uint32_t core, volatile uint32_t *dst)
{
  uint64_t pmcr = 0, start = 0, end = 0, t0 = 0, t1 = 0;
  uint32_t mhz = 0;
  __asm__ volatile ("isb\n\tmrs %0, pmcr_el0" : "=r" (pmcr));
  if (((pmcr >> 11) & 31U) == 0) { dst[core & 7] = 0; return; }
  __asm__ volatile ("msr pmcr_el0, %0\n\tisb" :: "r" (pmcr | 3U) : "memory");
  __asm__ volatile ("msr pmcntenset_el0, %0\n\tisb" :: "r" ((uint64_t)(1ULL << 31)) : "memory");
  __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r" (t0));
  __asm__ volatile ("isb\n\tmrs %0, pmccntr_el0" : "=r" (start));
  do { __asm__ volatile ("isb\n\tmrs %0, cntvct_el0" : "=r" (t1)); } while ((t1 - t0) < 19200ULL);
  __asm__ volatile ("isb\n\tmrs %0, pmccntr_el0" : "=r" (end));
  __asm__ volatile ("msr pmcntenclr_el0, %0\n\tisb" :: "r" ((uint64_t)(1ULL << 31)) : "memory");
  if ((end > start) && (t1 > t0)) {
    mhz = static_cast<uint32_t> (((end - start) * 192ULL) / ((t1 - t0) * 10ULL));
  }
  dst[core & 7] = mhz;
}

static void measureCoreClock (uint32_t core)
{
  measureCoreClockInto (core, armcpu_core_mhz);
}

static bool gClockProbe = false;

// S5z36: one post-write sample per core. Called from the timer branch of the
// interrupt handler after gta4l_cpufreq_init() has written the performance
// state; the mask makes it a no-op on every later tick and on cores that
// already sampled.
static void measureCoreClockAfterWrite (uint32_t core)
{
  uint32_t bit = 1U << (core & 7U);
  if ((__atomic_load_n (&armcpu_clock_rearm_mask, __ATOMIC_RELAXED) & bit) != 0) { return; }
  measureCoreClockInto (core, armcpu_core_mhz2);
  __atomic_fetch_or (&armcpu_clock_rearm_mask, bit, __ATOMIC_RELAXED);
}

void ArmCpu::initCPU (bool boot)
{
  unsigned clockProbe = 0;
  PE_parse_boot_argn ("armcpu-clock-probe", &clockProbe, sizeof (clockProbe));
  if (clockProbe != 0) { gClockProbe = true; measureCoreClock (logicalId); }
  if (secondary) {
    if (!boot) { panic ("ArmCpu: secondary resume is unsupported"); }
    armcpu_smp_step[logicalId] = 5;
    uint64_t mpidr;
    __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
    armcpu_smp_seen_mpidr[logicalId] = static_cast<uint32_t> (mpidr);
    // A failure is recorded and the core parked (rather than a panic that hides the other cores' state).
    if ((mpidr & 0xffff) != (affinity & 0xffff)) { armcpu_smp_fail[logicalId] = 1; for (;;) { __asm__ volatile ("wfe"); } }
    if (!gRemoteGic && !wakeRedistributor (true)) { armcpu_smp_fail[logicalId] = 2; for (;;) { __asm__ volatile ("wfe"); } }
    armcpu_smp_step[logicalId] = 6;
    enableGic ();
    if (gSpiIpi && !gGicV2) { spiIpiConfigure (gDist, logicalId, affinity); }
    // The shared IOCPUInterruptController blocks registrations until every core is enabled, so the secondary cores
    // install their handler directly. ml_install_interrupt_handler() records it in the calling core's cpu_data.
    ml_install_interrupt_handler (this, static_cast<int> (logicalId), this, reinterpret_cast<IOInterruptHandler> (&ArmCpu::dispatch), nullptr);
    enableCPUTimeBase (true);
    setCPUState (kIOCPUStateRunning);
    armcpu_smp_step[logicalId] = 7;
    __atomic_fetch_add (&armcpu_smp_running, 1, __ATOMIC_RELAXED);
    // XNU clears SIGPdisabled for a core the first time that core takes an IPI, and cpu_signal() silently skips a core until then; Apple's
    // CPU driver provokes it with a self-IPI from initCPU (osfmk/kern/machine.c, processor_up).
    if (gSelfIpi) { signalCPU (this); }
    return;
  }
  if (!boot) { panic ("ArmCpu: secondary/resume CPU startup is unsupported"); }
  if (skipGic) {
    // Explicit A/B hardware diagnostic: do not touch GIC MMIO or enable an
    // interrupt source. CPU registration still happens; the timer is left off.
    setCPUState (kIOCPUStateRunning);
    return;
  }
  // The 18.7.12 kernel starts the boot processor (cpu_start -> cpu_machine_init -> initCPU) before
  // ArmCpu::start() creates its IOCPUInterruptController. enableGic() enables the timer PPI, and
  // sleh_irq panics on a null cpu_data interrupt_handler, so install the dispatch handler directly
  // for that window; start() replaces it with the controller handler when it runs.
  if (gController == nullptr) {
    ml_install_interrupt_handler (this, static_cast<int> (logicalId), this,
        reinterpret_cast<IOInterruptHandler> (&ArmCpu::dispatch), nullptr);
  }
  enableGic ();
  if (!gGicV2) {
    armcpu_sgi_probe_g1 = probeBootSgi1 ();
    if (gSpiIpi) {
      unsigned gicIntids = ((read32 (dist, 4) & 31) + 1) * 32;
      if (gicIntids > 1020) { gicIntids = 1020; }
      if (armcpu_spi_ipi_base + 8 > gicIntids) {
        if (gicIntids < 40) { panic ("ArmCpu: GIC has too few SPIs for SPI-IPI"); }
        armcpu_spi_ipi_base = gicIntids - 8;
      }
      spiIpiConfigure (gDist, logicalId, affinity);
    }
  }
  enableCPUTimeBase (true);
  setCPUState (kIOCPUStateRunning);
  if (gSelfIpi) { signalCPU (this); }
}

void ArmCpu::dispatch (void *target, void *, void *, int)
{
  static_cast<ArmCpu *> (target)->interrupt ();
}

void ArmCpu::interrupt (void)
{
  unsigned drained=0;
  for (;;) {
    armcpu_irq_phase=1;
    uint64_t id;
    uint32_t intid;
    if (gGicV2) {
      id = read32 (gCpu, 0x0c);
      intid = static_cast<uint32_t> (id & 0x3ff);
    } else {
      __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (id));
      intid = static_cast<uint32_t> (id & 0xffffff);
    }
    armcpu_irq_id = intid;
    if (intid >= 1020) { armcpu_irq_phase=0;break; }
    if(diagnosePower && ++drained>128)panic("ArmCpu: IRQ drain exceeds 128 id=%llx timer=%llu IPI=%llu",id,armcpu_timer_interrupts,armcpu_ipi_interrupts);
    if (intid == armcpu_timer_intid) {
      __atomic_fetch_add (&armcpu_timer_interrupts, 1, __ATOMIC_RELAXED);
      armcpu_core_timer[logicalId & 7] = armcpu_core_timer[logicalId & 7] + 1;
      if (gClockProbe &&
          (__atomic_load_n (&armcpu_clock_rearm, __ATOMIC_RELAXED) != 0)) {
        measureCoreClockAfterWrite (logicalId);
      }
      armcpu_irq_phase=2;
      rtclock_intr (0);
      armcpu_irq_phase=3;
    } else if (intid == 0) {
      __atomic_fetch_add (&armcpu_ipi_interrupts, 1, __ATOMIC_RELAXED);
      armcpu_core_sgi[logicalId & 7] = armcpu_core_sgi[logicalId & 7] + 1;
      armcpu_irq_phase=4;
      if (ipi_handler != nullptr) { ipi_handler (); }
      armcpu_irq_phase=5;
    } else if (gSpiIpi && !gGicV2 && intid >= armcpu_spi_ipi_base && intid < armcpu_spi_ipi_base + 8) {
      __atomic_fetch_add (&armcpu_ipi_interrupts, 1, __ATOMIC_RELAXED);
      armcpu_core_sgi[logicalId & 7] = armcpu_core_sgi[logicalId & 7] + 1;
      armcpu_irq_phase = 4;
      if (ipi_handler != nullptr) { ipi_handler (); }
      armcpu_irq_phase = 5;
    } else {
      ArmCpuSpi *spi = nullptr;
      const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
      for (uint32_t slot = 0; intid >= 32 && slot < used && spi == nullptr; slot++) {
        if (gSpi[slot].id == intid) { spi = &gSpi[slot]; }
      }
      if (spi != nullptr) {
        armcpu_irq_phase = 7;
        spi->count = spi->count + 1;
        spi->handler (spi->context);
      } else if (intid >= 32 && gDist != 0) {
        __atomic_fetch_add (&armcpu_spi_unhandled, 1, __ATOMIC_RELAXED);
        armcpu_spi_unhandled_id = intid;
        write32 (gDist, 0x180 + (intid / 32) * 4, 1U << (intid % 32));
      } else {
        panic ("ArmCpu: unexpected architectural IRQ %llu", id);
      }
    }
    armcpu_irq_phase=6;
    if (gGicV2) {
      write32 (gCpu, 0x10, static_cast<uint32_t> (id));
    } else {
      __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (id) : "memory");
    }
  }
}

void ArmCpu::signalCPU (IOCPU *target)
{
  ArmCpu *peer = OSDynamicCast (ArmCpu, target);
  if (peer == nullptr) {
    panic ("ArmCpu: unsupported CPU signal target");
  }
  uint64_t aff = peer->signalTarget ();
  __atomic_fetch_add (&armcpu_ipi_sent, 1, __ATOMIC_RELAXED);
  if (gGicV2) {
    // Only the boot CPU is enabled on the GICv2 path. GICD_ITARGETSR0 gives
    // its CPU-interface mask; the SGIR target-list field starts at bit 16.
    if (peer->secondary) { panic ("ArmCpu: GICv2 secondary CPU signal unsupported"); }
    uint32_t mask = gGicV2TargetMask != 0 ? gGicV2TargetMask : 1;
    __asm__ volatile ("dsb ishst" ::: "memory");
    write32 (gDist, 0xf00, mask << 16);
    __asm__ volatile ("dsb sy" ::: "memory");
    return;
  }
  if ((aff & 0xff) >= 16) {
    panic ("ArmCpu: unsupported CPU signal target");
  }
  uint64_t sgi = ((aff & 0xff00000000ULL) << 16) | ((aff & 0xff0000) << 16) |
                 ((aff & 0xff00) << 8) | (1ULL << (aff & 0xff));
  if (gSpiIpi) { spiIpiSend (gDist, peer->logicalId & 7); return; }
  __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
}

// Diagnostic: sends SGI 0 to the core whose MPIDR affinity is aff (the DT "reg" value, e.g. 0x100 for core 1) exactly as signalCPU
// does. The handler on the target runs the kernel's IPI callback with nothing pending, which is harmless. Returns nothing: the caller
// compares armcpu_ipi_interrupts before and after.
// Read-only snapshot of the GIC state that decides whether SGI 0 reaches the core with MPIDR affinity aff: its redistributor's SGI frame and
// the distributor control register. out: 0 IGROUPR0, 1 ISENABLER0, 2 ISPENDR0, 3 IGRPMODR0, 4 GICR_WAKER, 5 GICD_CTLR, 6 IPRIORITYR0, 7 found(1).
// GICv2: 0 IGROUPR0, 1 ISENABLER0, 2 ISPENDR0, 3 ICFGR0, 4 GICC_CTLR, 5 GICD_CTLR, 6 GICC_PMR, 7 found(1).
// armcpu_gic_diag_stage names the access in progress, so a read that never returns is identified from another thread:
// 0x100+frame walk, 2 IGROUPR0, 3 ISENABLER0, 4 ISPENDR0, 5 IGRPMODR0, 6 WAKER, 7 GICD_CTLR, 8 IPRIORITYR0, 9 done, 0xe not found.
volatile uint32_t armcpu_gic_diag_stage = 0;
extern "C" void armcpu_gic_diag (uint64_t aff, uint32_t *out)
{
  for (unsigned i = 0; i < 8; i++) { out[i] = 0xdeadbeef; }
  if (gGicV2) {
    if (gDist == 0 || gCpu == 0) { armcpu_gic_diag_stage = 0xe; return; }
    armcpu_gic_diag_stage = 2; out[0] = read32 (gDist, 0x80);
    armcpu_gic_diag_stage = 3; out[1] = read32 (gDist, 0x100);
    armcpu_gic_diag_stage = 4; out[2] = read32 (gDist, 0x200);
    armcpu_gic_diag_stage = 5; out[3] = read32 (gDist, 0xc00);
    armcpu_gic_diag_stage = 6; out[4] = read32 (gCpu, 0x00);
    armcpu_gic_diag_stage = 7; out[5] = read32 (gDist, 0x00);
    armcpu_gic_diag_stage = 8; out[6] = read32 (gCpu, 0x04);
    out[7] = 1;
    armcpu_gic_diag_stage = 9;
    return;
  }
  if (gDist == 0 || gFrames == 0) { armcpu_gic_diag_stage = 0xe; return; }
  const uint32_t target = static_cast<uint32_t> ((aff & 0xffffff) | ((aff >> 8) & 0xff000000));
  for (uint64_t offset = 0; offset + 0x20000 <= gFramesSize;) {
    armcpu_gic_diag_stage = 0x100 + static_cast<uint32_t> (offset >> 16);
    const uint64_t typer = *reinterpret_cast<volatile uint64_t *> (gFrames + offset + 8);
    if (static_cast<uint32_t> (typer >> 32) == target) {
      const uintptr_t redist = gFrames + offset, sgi = redist + 0x10000;
      armcpu_gic_diag_stage = 2; out[0] = read32 (sgi, 0x80);
      armcpu_gic_diag_stage = 3; out[1] = read32 (sgi, 0x100);
      armcpu_gic_diag_stage = 4; out[2] = read32 (sgi, 0x200);
      armcpu_gic_diag_stage = 5; out[3] = read32 (sgi, 0xd00);
      armcpu_gic_diag_stage = 6; out[4] = read32 (redist, 0x14);
      armcpu_gic_diag_stage = 7; out[5] = read32 (gDist, 0);
      armcpu_gic_diag_stage = 8; out[6] = read32 (sgi, 0x400);
      out[7] = 1;
      armcpu_gic_diag_stage = 9;
      return;
    }
    if ((typer & 16) != 0) { break; }
    offset += gRedistStride != 0 ? gRedistStride : ((typer & 2) != 0 ? 0x40000 : 0x20000);
  }
  armcpu_gic_diag_stage = 0xe;
}

// GICv3: does an SGI sent to the calling core itself become pending at its own CPU interface, and which INTIDs? Only system
// registers are used (no GIC MMIO). With IRQs masked, SGIs 0..15 are sent one at a time to this core's own MPIDR affinity
// through ICC_SGI1R_EL1 (Group 1) and, when that shows nothing, through ICC_SGI0R_EL1 (Group 0); ICC_HPPIR1_EL1 /
// ICC_HPPIR0_EL1 is polled and a pending SGI is acknowledged and ended here so the kernel never sees it. out[8], out[9]:
// CNTVCT ticks of one ICC_SGI1R_EL1 write and of one ICC_PMR_EL1 read (a trapped write costs far more).
// out: 0 MPIDR, 1 INTIDs pending as Group 1, 2 INTIDs pending as Group 0, 3 ICC_PMR, 4 ICC_IGRPEN1, 5 ICC_SRE, 6 ICC_CTLR, 7 ICC_RPR.
// GICv2: reads the banked GICC state only; out 3 GICC_PMR, 4 GICC_CTLR, 6 GICC_IIDR, 7 GICC_RPR.
extern "C" void armcpu_sgi_selfprobe (uint64_t *out)
{
  uint64_t mpidr, daif, v;
  __asm__ volatile ("mrs %0, mpidr_el1" : "=r" (mpidr));
  __asm__ volatile ("mrs %0, daif" : "=r" (daif));
  for (unsigned i = 0; i < 10; i++) { out[i] = 0; }
  out[0] = mpidr;
  __asm__ volatile ("msr daifset, #2\n\tisb" ::: "memory");
  if (gGicV2) {
    if (gCpu != 0) {
      out[3] = read32 (gCpu, 0x04);
      out[4] = read32 (gCpu, 0x00);
      out[6] = read32 (gCpu, 0xfc);
      out[7] = read32 (gCpu, 0x14);
    }
    __asm__ volatile ("msr daif, %0\n\tisb" :: "r" (daif) : "memory");
    return;
  }
  __asm__ volatile ("mrs %0, icc_pmr_el1" : "=r" (v)); out[3] = v;
  __asm__ volatile ("mrs %0, icc_igrpen1_el1" : "=r" (v)); out[4] = v;
  __asm__ volatile ("mrs %0, icc_sre_el1" : "=r" (v)); out[5] = v;
  __asm__ volatile ("mrs %0, icc_ctlr_el1" : "=r" (v)); out[6] = v;
  __asm__ volatile ("mrs %0, icc_rpr_el1" : "=r" (v)); out[7] = v;
  if ((mpidr & 0xff) < 16) {
    const uint64_t base = ((mpidr & 0xff00000000ULL) << 16) | ((mpidr & 0xff0000) << 16) | ((mpidr & 0xff00) << 8) | (1ULL << (mpidr & 0xff));
    for (uint64_t intid = 0; intid < 16; intid++) {
      const uint64_t sgi = base | (intid << 24);
      uint64_t h = 1023, ta, tb;
      __asm__ volatile ("dsb ishst\n\tisb\n\tmrs %0, cntvct_el0\n\tisb" : "=r" (ta) :: "memory");
      __asm__ volatile ("msr icc_sgi1r_el1, %0\n\tisb\n\tmrs %1, cntvct_el0" : "=r" (tb) : "r" (sgi) : "memory");
      if (intid == 0) { out[8] = tb - ta; }
      for (unsigned polls = 0; polls < 400; polls++) {
        __asm__ volatile ("mrs %0, icc_hppir1_el1" : "=r" (h));
        if ((h & 0xffffff) == intid) { break; }
        __asm__ volatile ("isb" ::: "memory");
      }
      if ((h & 0xffffff) == intid) {
        out[1] |= 1ULL << intid;
        __asm__ volatile ("mrs %0, icc_iar1_el1" : "=r" (v));
        __asm__ volatile ("msr icc_eoir1_el1, %0\n\tisb" :: "r" (v) : "memory");
        continue;
      }
      __asm__ volatile ("dsb ishst\n\tmsr icc_sgi0r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
      for (unsigned polls = 0; polls < 400; polls++) {
        __asm__ volatile ("mrs %0, icc_hppir0_el1" : "=r" (h));
        if ((h & 0xffffff) == intid) { break; }
        __asm__ volatile ("isb" ::: "memory");
      }
      if ((h & 0xffffff) == intid) {
        out[2] |= 1ULL << intid;
        __asm__ volatile ("mrs %0, icc_iar0_el1" : "=r" (v));
        __asm__ volatile ("msr icc_eoir0_el1, %0\n\tisb" :: "r" (v) : "memory");
      }
    }
  }
  {
    uint64_t ta, tb;
    __asm__ volatile ("isb\n\tmrs %0, cntvct_el0\n\tisb\n\tmrs %2, icc_pmr_el1\n\tisb\n\tmrs %1, cntvct_el0" : "=r" (ta), "=r" (tb), "=r" (v) :: "memory");
    out[9] = tb - ta;
  }
  __asm__ volatile ("msr daif, %0\n\tisb" :: "r" (daif) : "memory");
}

extern "C" void armcpu_ipi_selftest (uint64_t aff)
{
  armcpu_ipi_selftest_sent = armcpu_ipi_selftest_sent + 1;
  if (gGicV2) {
    if (gDist != 0) {
      const uint32_t mask = gGicV2TargetMask != 0 ? gGicV2TargetMask : 1;
      __asm__ volatile ("dsb ishst" ::: "memory");
      write32 (gDist, 0xf00, mask << 16);
      __asm__ volatile ("dsb sy" ::: "memory");
    }
    return;
  }
  uint64_t sgi = ((aff & 0xff00000000ULL) << 16) | ((aff & 0xff0000) << 16) | ((aff & 0xff00) << 8) | (1ULL << (aff & 0xff));
  if (gSpiIpi) { spiIpiSend (gDist, static_cast<uint32_t> ((aff >> 8) & 7)); return; }
  __asm__ volatile ("dsb ishst\n\tmsr icc_sgi1r_el1, %0\n\tisb" :: "r" (sgi) : "memory");
}

void ArmCpu::enableCPUTimeBase (bool enabled)
{
  uint64_t value = enabled ? 1 : 2;
  __asm__ volatile ("msr cntv_ctl_el0, %0\n\tisb" :: "r" (value) : "memory");
}

void ArmCpu::quiesceCPU (void)
{
  armcpu_quiesce_calls=armcpu_quiesce_calls+1;
  if(diagnosePower)panic("ArmCpu: unsupported quiesce requested before timer/GIC disable caller=%p halt=%u timer=%llu phase=%u",__builtin_return_address(0),armcpu_halt_calls,armcpu_timer_interrupts,armcpu_irq_phase);
  enableCPUTimeBase (false);
  if (gGicV2) {
    if (gCpu != 0) {
      write32 (gCpu, 0x04, 0);
      write32 (gCpu, 0x00, 0);
    }
    return;
  }
  uint64_t value = 0;
  __asm__ volatile ("msr icc_igrpen1_el1, %0\n\tdsb sy\n\tisb" :: "r" (value) : "memory");
}

void ArmCpu::haltCPU (void)
{
  armcpu_halt_calls=armcpu_halt_calls+1;
  quiesceCPU ();
  setCPUState (kIOCPUStateStopped);
  __asm__ volatile ("msr daifset, #15" ::: "memory");
  for (;;) { __asm__ volatile ("wfi"); }
}

// The new core runs with its MMU and caches off until start_cpu enables them, so it reads the reset vector, ResetHandlerData
// and the boot arguments from memory. Write those lines back to the point of coherency first: on this SoC the boot CPU's
// dirty cache lines are not guaranteed to be visible to a core with caches off (XNU only flushes the per-CPU data).
static void cleanToMemory (const void *start, size_t length)
{
  uint64_t ctr;
  __asm__ volatile ("mrs %0, ctr_el0" : "=r" (ctr));
  uintptr_t line = static_cast<uintptr_t> (4) << ((ctr >> 16) & 15);
  uintptr_t address = reinterpret_cast<uintptr_t> (start) & ~(line - 1), end = reinterpret_cast<uintptr_t> (start) + length;
  for (; address < end; address += line) { __asm__ volatile ("dc civac, %0" :: "r" (address) : "memory"); }
  __asm__ volatile ("dsb sy\n\tisb" ::: "memory");
}

kern_return_t ArmCpu::startCPU (vm_offset_t, vm_offset_t)
{
  if (!secondary) { return KERN_NOT_SUPPORTED; }
  bool hvc = false;
  if (!psciConduit (&hvc)) { armcpu_smp_psci_rc[logicalId] = -1001; return KERN_NOT_SUPPORTED; }
  armcpu_smp_conduit = hvc ? 2 : 1;
  // PSCI 0.2 CPU_ON (SMC64 function id); the entry point is the kernel's physical reset vector page, whose reset
  // code selects this core's cpu_data entry by MPIDR affinity. The context id is unused by that code.
  uint64_t entry = static_cast<uint64_t> (ml_static_vtop (reinterpret_cast<vm_offset_t> (LowResetVectorBase)));
  cleanToMemory (LowResetVectorBase, 0x10000);   // reset vector, start_cpu and the code up to the MMU enable
  cleanToMemory (ResetHandlerData, 0x1000);
  cleanToMemory (const_boot_args, 0x1000);
  armcpu_smp_step[logicalId] = 4;
  int64_t result = psciCall (hvc, 0xc4000003ULL, affinity & 0xff00ffffffULL, entry, 0);
  armcpu_smp_psci_rc[logicalId] = static_cast<int32_t> (result);
  return result == 0 ? KERN_SUCCESS : KERN_FAILURE;
}

const OSSymbol *ArmCpu::getCPUName (void)
{
  return cpuName;
}

// Readback after configuration: bit 0 group 1 (as read back), bit 1 enabled, bit 2 edge, bits 8..15 priority.
extern "C" IOReturn armcpu_spi_attach (uint32_t intid, bool edge, void (*handler) (void *), void *context,
                                       uint32_t *readback, uint64_t *router)
{
  if (gDist == 0 || armcpu_gic_ready == 0 || handler == nullptr) { return kIOReturnNotReady; }
  const unsigned interrupts = gGicV2 ? gGicV2Interrupts : static_cast<unsigned> (((read32 (gDist, 4) & 31) + 1) * 32);
  if (intid < 32 || intid >= 1020 || intid >= interrupts) { return kIOReturnBadArgument; }
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    if (gSpi[slot].id == intid) { return kIOReturnExclusiveAccess; }
  }
  if (used >= ARMCPU_SPI_SLOTS) { return kIOReturnNoResources; }
  const uint32_t word = (intid / 32) * 4, bit = 1U << (intid % 32);
  write32 (gDist, 0x180 + word, bit); // ICENABLER while it is reconfigured
  if (!gGicV2 && !waitClear (gDist, 0, 1U << 31)) { return kIOReturnTimeout; }
  if (!gGicV2) {
    write32 (gDist, 0x80 + word, read32 (gDist, 0x80 + word) | bit); // GICv3 group 1
  }
  *reinterpret_cast<volatile uint8_t *> (gDist + 0x400 + intid) = 0xa0;
  const unsigned cfg = 0xc00 + (intid / 16) * 4, shift = (intid % 16) * 2 + 1;
  write32 (gDist, cfg, (read32 (gDist, cfg) & ~(1U << shift)) | ((edge ? 1U : 0U) << shift));
  if (gGicV2) {
    if (gGicV2TargetMask != 0) {
      *reinterpret_cast<volatile uint8_t *> (gDist + 0x800 + intid) = static_cast<uint8_t> (gGicV2TargetMask);
    }
  } else {
    *reinterpret_cast<volatile uint64_t *> (gDist + 0x6000 + 8 * intid) = gBootAffinity;
  }
  gSpi[used] = {intid, handler, context, 0};
  __atomic_store_n (&gSpiUsed, used + 1, __ATOMIC_RELEASE);
  __asm__ volatile ("dsb sy" ::: "memory");
  write32 (gDist, 0x100 + word, bit); // ISENABLER
  if (readback != nullptr) {
    *readback = ((read32 (gDist, 0x80 + word) & bit) ? 1U : 0U) | ((read32 (gDist, 0x100 + word) & bit) ? 2U : 0U) |
                (((read32 (gDist, cfg) >> shift) & 1U) << 2) |
                (static_cast<uint32_t> (*reinterpret_cast<volatile uint8_t *> (gDist + 0x400 + intid)) << 8);
  }
  if (router != nullptr) {
    if (gGicV2) {
      *router = gGicV2TargetMask;
    } else {
      *router = *reinterpret_cast<volatile uint64_t *> (gDist + 0x6000 + 8 * intid);
    }
  }
  return kIOReturnSuccess;
}

extern "C" uint64_t armcpu_spi_count (uint32_t intid)
{
  const uint32_t used = __atomic_load_n (&gSpiUsed, __ATOMIC_ACQUIRE);
  for (uint32_t slot = 0; slot < used; slot++) {
    if (gSpi[slot].id == intid) { return gSpi[slot].count; }
  }
  return 0;
}
