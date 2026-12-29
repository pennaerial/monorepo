// QEMU 8.2 user-mode plugin, AArch64 Linux guest, single-threaded measured loop.
// The syscall markers in compute.py exclude PNG storage, decompression and logging.
#include <inttypes.h>
#include <qemu-plugin.h>
#include <stdio.h>
#include <string.h>

QEMU_PLUGIN_EXPORT int qemu_plugin_version = QEMU_PLUGIN_VERSION;

static FILE *stream;
static uint64_t instructions;
static uint64_t start;
static uint64_t after_vision;
static int stage;

static void translate(qemu_plugin_id_t id, struct qemu_plugin_tb *tb)
{
  qemu_plugin_register_vcpu_tb_exec_inline(tb, QEMU_PLUGIN_INLINE_ADD_U64, &instructions, qemu_plugin_tb_n_insns(tb));
}

static void marker(
    qemu_plugin_id_t id,
    unsigned int cpu,
    int64_t number,
    uint64_t a1,
    uint64_t a2,
    uint64_t a3,
    uint64_t a4,
    uint64_t a5,
    uint64_t a6,
    uint64_t a7,
    uint64_t a8
)
{
  enum {
    AARCH64_GETUID = 174,
    AARCH64_GETEUID = 175,
    AARCH64_GETGID = 176
  };
  if (cpu != 0) {
    return;
  }
  if (number == AARCH64_GETUID) {
    stage = 1;
    start = instructions;
  } else if (number == AARCH64_GETEUID && stage == 1) {
    after_vision = instructions;
    stage = 2;
  } else if (number == AARCH64_GETGID && stage == 2) {
    fprintf(stream, "%" PRIu64 ",%" PRIu64 "\n", after_vision - start, instructions - after_vision);
    fflush(stream);
    stage = 0;
  }
}

QEMU_PLUGIN_EXPORT int qemu_plugin_install(qemu_plugin_id_t id, const qemu_info_t *info, int argc, char **argv)
{
  if (argc != 1 || strncmp(argv[0], "out=", 4) || !(stream = fopen(argv[0] + 4, "wx"))) {
    fprintf(stderr, "Pass one new file for ARM instruction counts\n");
    return 1;
  }
  qemu_plugin_register_vcpu_tb_trans_cb(id, translate);
  qemu_plugin_register_vcpu_syscall_cb(id, marker);
  return 0;
}
