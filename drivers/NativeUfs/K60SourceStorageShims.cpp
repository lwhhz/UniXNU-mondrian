// Minimal glue for the upstream source-storage runtime.
//
// SourceStorage.cpp and its 27 policy helpers expect the vendor diagnostic
// counters and a few optional UFS helpers. Our own driver exports the factory
// (native_ufs_source_create) and the real block devices; the symbols below are
// observation-only or bench-only and are deliberately inert here. Keeping them
// in one small translation unit avoids dragging the whole vendor driver in.
#include <stdint.h>

extern "C" {
volatile uint64_t boot_log_errors = 0;
volatile uint64_t boot_log_rounds = 0;
volatile uint64_t boot_log_state = 0;
volatile uint64_t boot_log_open_refusal = 0;
void boot_log_tick(uint64_t) {}

int native_ufs_part_read(uint32_t, uint64_t, uint32_t, void *) { return -1; }
int native_ufs_part_find(const char *, uint32_t *, uint64_t *, uint64_t *) { return -1; }
int native_ufs_dme_get(uint32_t, uint32_t, uint32_t *) { return -1; }
void native_ufs_set_spin(uint32_t) {}
void native_ufs_set_zero_copy(int) {}
volatile uint64_t native_ufs_block_authenticates = 0;

// SourceStorage.cpp asks the linker for the vendor objects' static initialisers
// by name. The build moves those initialisers out of __mod_init_func and makes
// them global (scripts/build-sheng-source-storage.py defer_macho_init), so they
// really run, once, from native_source_storage_start() after IOStorageFamily
// has loaded. Do not define no-op stand-ins for IOBlockStorageDevice or
// NativeUfs here: they would bind instead of the real initialisers and leave
// the metaclass unregistered.
//
// NativeRamBlock is different: stage 0 does not build that source (it pulls in
// the UFS store backends), so its initialiser has no definition to defer. The
// runtime only reaches it when native-source-storage=1 starts the RAM disk, and
// that path is not enabled yet; keep a no-op until the RAM block is compiled in.
void k60_sub_native_ram() __asm("__GLOBAL__sub_I_NativeRamBlock.cpp");
void k60_sub_native_ram() {}
}
