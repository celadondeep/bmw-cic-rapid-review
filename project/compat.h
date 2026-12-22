/* QNX Neutrino 6.3.2 SH-4, Building Embedded Systems, "asinfo".
 * Only the fields used for the existing RAM range check are accessed.
 * Unused 32-bit callback and spare word are opaque here. */
#include <stdint.h>
#include <stddef.h>
#include <sys/syspage.h>
#include <hw/pci.h>
#if PCI_CMD_MEM != 2 || PCI_CMD_MASTER != 4
#error "PCI command values differ"
#endif
#undef PCI_CMD_MEM
#undef PCI_CMD_MASTER
struct asinfo_entry {
    uint64_t start, end;
    uint16_t owner, name, attr, priority;
    uint32_t reserved[2];
};
struct strings_entry { char data[1]; };
_Static_assert(sizeof(void*) == 4 && sizeof(struct asinfo_entry) == 32 &&
               offsetof(struct asinfo_entry, name) == 18, "unexpected system page layout");

