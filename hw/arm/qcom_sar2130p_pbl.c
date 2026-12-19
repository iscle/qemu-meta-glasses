/*
 * Qualcomm SAR2130P primary boot loader (mask ROM) replacement
 *
 * The real PBL is mask ROM and not available.  Its visible effects are
 * reproduced here: it reads the XBL container, which is a sequence of ELF
 * images (TME sequencer patch, TME firmware, XBL loader), places their
 * segments, writes a shared data block and enters the XBL loader at EL3 with
 * the address of that block in x0.  The eMMC, which it boots from, is left
 * initialized and selected.
 *
 * The layout of the shared data block was recovered from its consumers in
 * the XBL loader.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "elf.h"
#include "exec/cpu-common.h"
#include "hw/core/loader.h"
#include "hw/arm/qcom_sar2130p.h"
#include "system/address-spaces.h"

/* Qualcomm encodes the segment type in p_flags[26:24] */
#define QC_PHDR_TYPE(flags)     extract32(flags, 24, 3)
#define QC_PHDR_TYPE_HASH       2
#define QC_PHDR_TYPE_PHDR       7

#define PBL_SHARED_VERSION      0x10000
#define PBL_SHARED_ADDR         0x149fd000
#define PBL_LOG_ADDR            0x149fe000
#define PBL_SHARED_ENTRIES      16

#define PBL_MMC_RCA             2

#define PBL_CPU_HZ              600000000   /* only reported in the log */

enum {
    PBL_SHARED_PATCH_VERSION = 1,
    PBL_SHARED_CPU_HZ = 3,
    PBL_SHARED_BOOT_DEVICE = 4,     /* boot media type */
    PBL_SHARED_SECBOOT = 5,         /* image authentication override */
    PBL_SHARED_DEVPROG = 7,         /* device programmer descriptor */
    PBL_SHARED_LOG = 9,
    PBL_SHARED_LOG_SIZE = 10,
};

typedef struct QEMU_PACKED PblSharedEntry {
    uint64_t id;
    uint64_t value;
    uint8_t valid;
    uint8_t pad[7];
} PblSharedEntry;

typedef struct QEMU_PACKED PblShared {
    uint32_t version;
    uint32_t count;
    PblSharedEntry entry[PBL_SHARED_ENTRIES];
} PblShared;

static bool pbl_place(const uint8_t *img, size_t len, uint64_t off,
                      uint64_t filesz, uint64_t memsz, uint64_t addr,
                      Error **errp)
{
    g_autofree char *name = g_strdup_printf("pbl.seg@%" PRIx64, addr);
    g_autofree uint8_t *buf = NULL;

    if (memsz < filesz || off > len || filesz > len - off ||
        memsz > 16 * MiB) {
        error_setg(errp, "XBL container: bad segment at 0x%" PRIx64, addr);
        return false;
    }
    if (!memsz) {
        return true;
    }
    buf = g_malloc0(memsz);
    memcpy(buf, img + off, filesz);
    rom_add_blob_fixed(name, buf, memsz, addr);
    return true;
}

/*
 * Load one ELF image of the container. Returns its length, or 0 on error.
 * @machine and @entry identify it.
 */
static uint64_t pbl_load_elf(const uint8_t *img, size_t len,
                             uint16_t *machine, uint64_t *entry, Error **errp)
{
    uint64_t end = 0;

    if (len < sizeof(Elf64_Ehdr) || memcmp(img, ELFMAG, SELFMAG)) {
        error_setg(errp, "XBL container: ELF header expected");
        return 0;
    }
    if (img[EI_CLASS] == ELFCLASS64) {
        const Elf64_Ehdr *eh = (const Elf64_Ehdr *)img;

        *machine = lduw_le_p(&eh->e_machine);
        *entry = ldq_le_p(&eh->e_entry);
        for (int i = 0; i < lduw_le_p(&eh->e_phnum); i++) {
            uint64_t o = ldq_le_p(&eh->e_phoff) + i * sizeof(Elf64_Phdr);
            const Elf64_Phdr *ph = (const Elf64_Phdr *)(img + o);
            uint64_t off, filesz;

            if (o + sizeof(*ph) > len) {
                error_setg(errp, "XBL container: truncated program header");
                return 0;
            }
            off = ldq_le_p(&ph->p_offset);
            filesz = ldq_le_p(&ph->p_filesz);
            end = MAX(end, off + filesz);
            if (ldl_le_p(&ph->p_type) == PT_LOAD &&
                !pbl_place(img, len, off, filesz, ldq_le_p(&ph->p_memsz),
                           ldq_le_p(&ph->p_paddr), errp)) {
                return 0;
            }
        }
    } else {
        const Elf32_Ehdr *eh = (const Elf32_Ehdr *)img;

        *machine = lduw_le_p(&eh->e_machine);
        *entry = ldl_le_p(&eh->e_entry);
        for (int i = 0; i < lduw_le_p(&eh->e_phnum); i++) {
            uint64_t o = ldl_le_p(&eh->e_phoff) + i * sizeof(Elf32_Phdr);
            const Elf32_Phdr *ph = (const Elf32_Phdr *)(img + o);
            uint64_t off, filesz;

            if (o + sizeof(*ph) > len) {
                error_setg(errp, "XBL container: truncated program header");
                return 0;
            }
            off = ldl_le_p(&ph->p_offset);
            filesz = ldl_le_p(&ph->p_filesz);
            end = MAX(end, off + filesz);
            if (ldl_le_p(&ph->p_type) == PT_LOAD &&
                !pbl_place(img, len, off, filesz, ldl_le_p(&ph->p_memsz),
                           ldl_le_p(&ph->p_paddr), errp)) {
                return 0;
            }
        }
    }
    return end;
}

static void pbl_shared_set(PblShared *sh, unsigned id, uint64_t value)
{
    sh->entry[id].id = cpu_to_le64(id);
    sh->entry[id].value = cpu_to_le64(value);
    sh->entry[id].valid = 1;
}

static void pbl_write(hwaddr addr, uint32_t value, unsigned size)
{
    uint32_t le = cpu_to_le32(value);

    address_space_write(&address_space_memory, addr, MEMTXATTRS_UNSPECIFIED,
                        &le, size);
}

static void pbl_mmc_command(unsigned index, uint32_t arg, unsigned flags)
{
    pbl_write(SAR2130P_SDHC1_BASE + 0x08, arg, 4);
    pbl_write(SAR2130P_SDHC1_BASE + 0x0c, (index << 8 | flags) << 16, 4);
    pbl_write(SAR2130P_SDHC1_BASE + 0x30, 0xffffffff, 4);
}

/* Identify the eMMC, give it address 2 and put it into the transfer state */
static void pbl_mmc_init(void)
{
    enum { RSP_NONE = 0, RSP_R1 = 0x1a, RSP_R1B = 0x1b, RSP_R2 = 0x09,
           RSP_R3 = 0x02 };
    const hwaddr base = SAR2130P_SDHC1_BASE;

    pbl_write(base + 0x29, 0x0b, 1);            /* bus power at 1.8 V */
    pbl_write(base + 0x248, 0xf, 4);            /* power request handled */
    pbl_write(base + 0x24c, 1, 4);
    pbl_write(base + 0x2c, 0x8005, 2);          /* clocks on, divided */
    pbl_write(base + 0x34, 0x07ff003f, 4);      /* latch all status bits */

    pbl_mmc_command(0, 0, RSP_NONE);
    pbl_mmc_command(1, 0x40ff8080, RSP_R3);
    pbl_mmc_command(2, 0, RSP_R2);
    pbl_mmc_command(3, PBL_MMC_RCA << 16, RSP_R1);
    pbl_mmc_command(7, PBL_MMC_RCA << 16, RSP_R1B);
    pbl_mmc_command(6, 0x03b70200, RSP_R1B);    /* EXT_CSD: 8 bit bus */
    pbl_write(base + 0x28, 0x38, 1);            /* 8 bit bus, 64-bit ADMA2 */
}

void sar2130p_pbl_run(QcomSar2130pState *s)
{
    CPUState *cs = CPU(&s->cpu[0]);

    pbl_mmc_init();
    cpu_set_pc(cs, s->pbl_entry);
    s->cpu[0].env.xregs[0] = PBL_SHARED_ADDR;
}

void sar2130p_pbl_init(QcomSar2130pState *s, const char *file, Error **errp)
{
    g_autofree gchar *img = NULL;
    g_autoptr(GError) gerr = NULL;
    PblShared sh = {
        .version = cpu_to_le32(PBL_SHARED_VERSION),
        .count = cpu_to_le32(PBL_SHARED_ENTRIES),
    };
    static const char log[] = "PBL, emulated\n";
    gsize len, pos = 0;

    if (!g_file_get_contents(file, &img, &len, &gerr)) {
        error_setg(errp, "cannot read XBL container: %s", gerr->message);
        return;
    }
    while (!s->pbl_entry) {
        uint16_t machine;
        uint64_t entry, n;

        n = pbl_load_elf((uint8_t *)img + pos, len - pos, &machine, &entry,
                         errp);
        if (!n) {
            return;
        }
        if (machine == EM_AARCH64) {
            s->pbl_entry = entry;
        }
        pos += n;
        /* images are 4-byte aligned; skip padding up to the next one */
        while (!s->pbl_entry && pos + 4 < len &&
               memcmp(img + pos, ELFMAG, SELFMAG)) {
            pos += 4;
        }
    }

    pbl_shared_set(&sh, PBL_SHARED_PATCH_VERSION, 0);
    pbl_shared_set(&sh, PBL_SHARED_CPU_HZ, PBL_CPU_HZ);
    pbl_shared_set(&sh, PBL_SHARED_BOOT_DEVICE, 5);
    pbl_shared_set(&sh, PBL_SHARED_SECBOOT, 0);
    pbl_shared_set(&sh, PBL_SHARED_DEVPROG, 0);
    pbl_shared_set(&sh, PBL_SHARED_LOG, PBL_LOG_ADDR);
    pbl_shared_set(&sh, PBL_SHARED_LOG_SIZE, sizeof(log));
    rom_add_blob_fixed("pbl.shared", &sh, sizeof(sh), PBL_SHARED_ADDR);
    rom_add_blob_fixed("pbl.log", log, sizeof(log), PBL_LOG_ADDR);
}
