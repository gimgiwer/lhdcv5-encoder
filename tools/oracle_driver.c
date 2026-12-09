#define _GNU_SOURCE
#include <elf.h>
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

/*
 * Minimal ARM64 Android Bionic ELF64 loader + offline oracle harness for
 * liblhdcv5.so running under qemu-aarch64-static (or native AArch64 Linux).
 */

typedef void *HANDLE_LHDCV5_BT;

typedef int32_t (*fn_register_log_cb_t)(void *cb, char *msg_buff, int32_t level, int32_t unused_level);
typedef int32_t (*fn_get_lib_auth_string_t)(uint8_t *str_buf, uint32_t buf_byte_size);
typedef int32_t (*fn_get_mem_req_t)(uint32_t version, uint32_t *mem_req_bytes);
typedef int32_t (*fn_get_handle_t)(uint32_t version, HANDLE_LHDCV5_BT handle, uint32_t mem_size);
typedef int32_t (*fn_free_handle_t)(HANDLE_LHDCV5_BT handle);
typedef int32_t (*fn_init_encoder_t)(HANDLE_LHDCV5_BT handle, uint32_t sampling_freq,
                                     uint32_t bits_per_sample, uint32_t bitrate_inx,
                                     uint32_t frame_duration, uint32_t mtu,
                                     uint32_t interval, uint32_t is_lossless_enable,
                                     uint32_t is_br128_enable);
typedef int32_t (*fn_get_block_size_t)(HANDLE_LHDCV5_BT handle, uint32_t *block_size);
typedef int32_t (*fn_enc_process_t)(HANDLE_LHDCV5_BT handle, void *p_pcm, uint32_t pcm_bytes,
                                    uint8_t *out_put, uint32_t out_buf_bytes,
                                    uint32_t *written, uint32_t *out_frames);
typedef int32_t (*fn_set_lossless_status_t)(HANDLE_LHDCV5_BT handle, uint32_t status_set);
typedef int32_t (*fn_get_lossless_status_t)(HANDLE_LHDCV5_BT handle, uint32_t *status);
typedef int32_t (*fn_get_lossless_enabled_t)(HANDLE_LHDCV5_BT handle, uint32_t *enabled);
typedef int32_t (*fn_set_lossless_raw_enabled_t)(HANDLE_LHDCV5_BT handle, uint32_t enabled);
typedef int32_t (*fn_get_target_bitrate_t)(HANDLE_LHDCV5_BT handle, uint32_t *bitrate);
typedef int32_t (*fn_set_target_bitrate_inx_t)(HANDLE_LHDCV5_BT handle, uint32_t bitrate_inx,
                                                uint32_t *bitrate_inx_set, bool upd_qual_status);
typedef int32_t (*fn_vbr_process_t)(HANDLE_LHDCV5_BT handle, int32_t vbr_type);
typedef int32_t (*fn_vbr_plus_process_t)(HANDLE_LHDCV5_BT handle, int32_t vbr_type);
typedef int32_t (*fn_get_current_mtu_t)(HANDLE_LHDCV5_BT handle, uint32_t *current_mtu);

static void stub_cxa_finalize(void *d) { (void)d; }
static int stub_cxa_atexit(void (*func)(void *), void *arg, void *dso) {
    (void)func; (void)arg; (void)dso;
    return 0;
}
static int stub_vsprintf_chk(char *s, int flag, size_t slen, const char *fmt, va_list ap) {
    (void)flag;
    if (slen == (size_t)-1) {
        return vsprintf(s, fmt, ap);
    }
    return vsnprintf(s, slen, fmt, ap);
}
static void stub_stack_chk_fail(void) {
    fprintf(stderr, "FATAL: __stack_chk_fail triggered inside loaded shared object\n");
    abort();
}
static void stub_sincos(double x, double *s, double *c) {
    *s = sin(x);
    *c = cos(x);
}

struct sym_map {
    const char *name;
    void *addr;
};

static const struct sym_map g_imports[] = {
    {"__cxa_finalize", (void *)stub_cxa_finalize},
    {"__cxa_atexit", (void *)stub_cxa_atexit},
    {"puts", (void *)puts},
    {"memcpy", (void *)memcpy},
    {"printf", (void *)printf},
    {"__vsprintf_chk", (void *)stub_vsprintf_chk},
    {"__stack_chk_fail", (void *)stub_stack_chk_fail},
    {"memset", (void *)memset},
    {"sincos", (void *)stub_sincos},
    {"sin", (void *)sin},
    {"cos", (void *)cos},
    {NULL, NULL}
};

static void *resolve_import(const char *name) {
    for (int i = 0; g_imports[i].name != NULL; i++) {
        if (strcmp(name, g_imports[i].name) == 0) {
            return g_imports[i].addr;
        }
    }
    return NULL;
}

struct loaded_so {
    uint8_t *base;
    size_t span;
    const Elf64_Sym *symtab;
    const char *strtab;
    size_t sym_count;
};

static int load_so(const char *path, struct loaded_so *out) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "fopen(%s) failed: %s\n", path, strerror(errno));
        return -1;
    }
    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (fsize <= 0) {
        fclose(f);
        return -1;
    }
    uint8_t *buf = malloc((size_t)fsize);
    if (!buf || fread(buf, 1, (size_t)fsize, f) != (size_t)fsize) {
        free(buf);
        fclose(f);
        return -1;
    }
    fclose(f);

    const Elf64_Ehdr *eh = (const Elf64_Ehdr *)buf;
    if (memcmp(eh->e_ident, ELFMAG, SELFMAG) != 0 || eh->e_machine != EM_AARCH64) {
        fprintf(stderr, "Not an AArch64 ELF64 file: %s\n", path);
        free(buf);
        return -1;
    }

    const Elf64_Phdr *ph = (const Elf64_Phdr *)(buf + eh->e_phoff);
    Elf64_Addr min_va = UINT64_MAX;
    Elf64_Addr max_va = 0;
    const Elf64_Phdr *dyn_ph = NULL;

    for (int i = 0; i < eh->e_phnum; i++) {
        if (ph[i].p_type == PT_LOAD) {
            if (ph[i].p_vaddr < min_va) min_va = ph[i].p_vaddr;
            Elf64_Addr end = ph[i].p_vaddr + ph[i].p_memsz;
            if (end > max_va) max_va = end;
        } else if (ph[i].p_type == PT_DYNAMIC) {
            dyn_ph = &ph[i];
        }
    }

    if (min_va != 0 || !dyn_ph) {
        fprintf(stderr, "Unsupported ELF layout (min_va=0x%lx, dyn=%p)\n",
                (unsigned long)min_va, (const void *)dyn_ph);
        free(buf);
        return -1;
    }

    size_t span = (max_va + 0x3fff) & ~(size_t)0x3fff;
    uint8_t *base = mmap(NULL, span, PROT_READ | PROT_WRITE | PROT_EXEC,
                         MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (base == MAP_FAILED) {
        fprintf(stderr, "mmap(%zu) failed: %s\n", span, strerror(errno));
        free(buf);
        return -1;
    }
    memset(base, 0, span);

    for (int i = 0; i < eh->e_phnum; i++) {
        if (ph[i].p_type == PT_LOAD && ph[i].p_filesz > 0) {
            memcpy(base + ph[i].p_vaddr, buf + ph[i].p_offset, ph[i].p_filesz);
        }
    }

    const Elf64_Dyn *dyn = (const Elf64_Dyn *)(base + dyn_ph->p_vaddr);
    const Elf64_Sym *symtab = NULL;
    const char *strtab = NULL;
    const Elf64_Rela *rela = NULL;
    size_t relasz = 0;
    const Elf64_Rela *jmprel = NULL;
    size_t pltrelsz = 0;
    const uint32_t *hash = NULL;
    void (**init_array)(void) = NULL;
    size_t init_arraysz = 0;

    for (; dyn->d_tag != DT_NULL; dyn++) {
        switch (dyn->d_tag) {
            case DT_SYMTAB:   symtab = (const Elf64_Sym *)(base + dyn->d_un.d_ptr); break;
            case DT_STRTAB:   strtab = (const char *)(base + dyn->d_un.d_ptr); break;
            case DT_RELA:     rela = (const Elf64_Rela *)(base + dyn->d_un.d_ptr); break;
            case DT_RELASZ:   relasz = dyn->d_un.d_val; break;
            case DT_JMPREL:   jmprel = (const Elf64_Rela *)(base + dyn->d_un.d_ptr); break;
            case DT_PLTRELSZ: pltrelsz = dyn->d_un.d_val; break;
            case DT_HASH:     hash = (const uint32_t *)(base + dyn->d_un.d_ptr); break;
            case DT_INIT_ARRAY: init_array = (void (**)(void))(base + dyn->d_un.d_ptr); break;
            case DT_INIT_ARRAYSZ: init_arraysz = dyn->d_un.d_val; break;
        }
    }

    if (!symtab || !strtab || !hash) {
        fprintf(stderr, "Missing dynamic symtab/strtab/hash\n");
        free(buf);
        return -1;
    }

    size_t sym_count = hash[1]; /* nchain in SYSV DT_HASH */

    const Elf64_Rela *tables[2] = {rela, jmprel};
    size_t sizes[2] = {relasz, pltrelsz};

    for (int t = 0; t < 2; t++) {
        if (!tables[t] || sizes[t] == 0) continue;
        size_t n = sizes[t] / sizeof(Elf64_Rela);
        for (size_t i = 0; i < n; i++) {
            uint64_t r_offset = tables[t][i].r_offset;
            uint32_t r_type = ELF64_R_TYPE(tables[t][i].r_info);
            uint32_t r_sym = ELF64_R_SYM(tables[t][i].r_info);
            int64_t r_addend = tables[t][i].r_addend;
            uint64_t *slot = (uint64_t *)(base + r_offset);

            if (r_type == R_AARCH64_RELATIVE) {
                *slot = (uint64_t)(base + r_addend);
            } else if (r_type == R_AARCH64_GLOB_DAT || r_type == R_AARCH64_JUMP_SLOT ||
                       r_type == R_AARCH64_ABS64) {
                if (r_sym >= sym_count) {
                    fprintf(stderr, "Symbol index out of range: %u\n", r_sym);
                    free(buf);
                    return -1;
                }
                const Elf64_Sym *sym = &symtab[r_sym];
                const char *sname = strtab + sym->st_name;
                void *resolved = NULL;
                if (sym->st_shndx != SHN_UNDEF) {
                    resolved = (void *)(base + sym->st_value);
                } else {
                    resolved = resolve_import(sname);
                    if (!resolved) {
                        fprintf(stderr, "Unresolved external symbol: %s\n", sname);
                        free(buf);
                        return -1;
                    }
                }
                *slot = (uint64_t)resolved + (r_type == R_AARCH64_ABS64 ? (uint64_t)r_addend : 0);
            } else {
                fprintf(stderr, "Unsupported relocation type %u at 0x%lx\n",
                        r_type, (unsigned long)r_offset);
                free(buf);
                return -1;
            }
        }
    }

    __builtin___clear_cache((char *)base, (char *)(base + span));

    if (init_array && init_arraysz > 0) {
        size_t cnt = init_arraysz / sizeof(void (*)(void));
        for (size_t i = 0; i < cnt; i++) {
            if (init_array[i]) init_array[i]();
        }
    }

    free(buf);
    out->base = base;
    out->span = span;
    out->symtab = symtab;
    out->strtab = strtab;
    out->sym_count = sym_count;
    return 0;
}

static void *lookup_so_sym(const struct loaded_so *so, const char *name) {
    for (size_t i = 0; i < so->sym_count; i++) {
        if (so->symtab[i].st_shndx == SHN_UNDEF) continue;
        const char *sname = so->strtab + so->symtab[i].st_name;
        if (strcmp(sname, name) == 0) {
            return (void *)(so->base + so->symtab[i].st_value);
        }
    }
    return NULL;
}

static bool g_verbose = false;
static char g_log_buf[1024];

static void lib_log_cb(char *msg) {
    if (g_verbose && msg) {
        fprintf(stderr, "[liblhdcv5] %s\n", msg);
    }
}

int main(int argc, char **argv) {
    const char *lib_path = "vendor_ref/aosp-lhdc-v525/libs/arm64-v8a/liblhdcv5.so";
    const char *in_path = NULL;
    const char *out_path = NULL;
    const char *meta_path = NULL;
    uint32_t sr = 48000;
    uint32_t bits = 16;
    uint32_t bitrate_inx = 8; /* HIGH1 = 1000k */
    uint32_t frame_dur = 50;  /* 5ms */
    uint32_t mtu = 1000;
    uint32_t interval = 20;
    uint32_t is_lossless = 0;
    uint32_t is_br128 = 0;
    int lossless_status = -1;
    int lossless_raw = -1;
    int vbr_mode = 0; /* 0=off, 1=vbr_process, 2=vbr_plus_process */
    bool probe_only = false;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--lib") == 0 && i + 1 < argc) lib_path = argv[++i];
        else if (strcmp(argv[i], "--in") == 0 && i + 1 < argc) in_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_path = argv[++i];
        else if (strcmp(argv[i], "--meta") == 0 && i + 1 < argc) meta_path = argv[++i];
        else if (strcmp(argv[i], "--sr") == 0 && i + 1 < argc) sr = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--bits") == 0 && i + 1 < argc) bits = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--bitrate-inx") == 0 && i + 1 < argc) bitrate_inx = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--frame-dur") == 0 && i + 1 < argc) frame_dur = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--mtu") == 0 && i + 1 < argc) mtu = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--interval") == 0 && i + 1 < argc) interval = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--lossless") == 0 && i + 1 < argc) is_lossless = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--br128") == 0 && i + 1 < argc) is_br128 = (uint32_t)strtoul(argv[++i], NULL, 0);
        else if (strcmp(argv[i], "--lossless-status") == 0 && i + 1 < argc) lossless_status = atoi(argv[++i]);
        else if (strcmp(argv[i], "--lossless-raw") == 0 && i + 1 < argc) lossless_raw = atoi(argv[++i]);
        else if (strcmp(argv[i], "--vbr") == 0 && i + 1 < argc) vbr_mode = atoi(argv[++i]);
        else if (strcmp(argv[i], "--verbose") == 0) g_verbose = true;
        else if (strcmp(argv[i], "--probe") == 0) probe_only = true;
        else {
            fprintf(stderr, "Unknown arg: %s\n", argv[i]);
            return 2;
        }
    }

    struct loaded_so so;
    if (load_so(lib_path, &so) != 0) return 1;

    fn_register_log_cb_t fn_reg_log = lookup_so_sym(&so, "lhdcv5_util_enc_register_log_cb");
    fn_get_lib_auth_string_t fn_auth = lookup_so_sym(&so, "lhdcv5_util_get_lib_auth_string");
    fn_get_mem_req_t fn_mem_req = lookup_so_sym(&so, "lhdcv5_util_get_mem_req");
    fn_get_handle_t fn_get_handle = lookup_so_sym(&so, "lhdcv5_util_get_handle");
    fn_free_handle_t fn_free_handle = lookup_so_sym(&so, "lhdcv5_util_free_handle");
    fn_init_encoder_t fn_init = lookup_so_sym(&so, "lhdcv5_util_init_encoder");
    fn_get_block_size_t fn_block_size = lookup_so_sym(&so, "lhdcv5_util_get_block_Size");
    fn_enc_process_t fn_process = lookup_so_sym(&so, "lhdcv5_util_enc_process");
    fn_set_lossless_status_t fn_set_ll_status = lookup_so_sym(&so, "lhdcv5_util_set_lossless_status");
    fn_get_lossless_status_t fn_get_ll_status = lookup_so_sym(&so, "lhdcv5_util_get_lossless_status");
    fn_get_lossless_enabled_t fn_get_ll_enabled = lookup_so_sym(&so, "lhdcv5_util_get_lossless_enabled");
    fn_set_lossless_raw_enabled_t fn_set_ll_raw = lookup_so_sym(&so, "lhdcv5_util_set_lossless_raw_enabled");
    fn_get_target_bitrate_t fn_get_br = lookup_so_sym(&so, "lhdcv5_util_get_target_bitrate");
    fn_vbr_process_t fn_vbr = lookup_so_sym(&so, "lhdcv5_util_vbr_process");
    fn_vbr_plus_process_t fn_vbr_plus = lookup_so_sym(&so, "lhdcv5_util_vbr_plus_process");
    fn_get_current_mtu_t fn_get_mtu = lookup_so_sym(&so, "lhdcv5_util_get_current_mtu");

    if (!fn_reg_log || !fn_mem_req || !fn_get_handle || !fn_init || !fn_block_size || !fn_process) {
        fprintf(stderr, "Missing required symbol in %s\n", lib_path);
        return 1;
    }

    int32_t ret = fn_reg_log((void *)lib_log_cb, g_log_buf, 0x87 /* DEBUG + RD_DEBUG bit7 */, 7);
    if (g_verbose) fprintf(stderr, "register_log_cb -> %d\n", ret);

    uint8_t auth_str[256] = {0};
    if (fn_auth) {
        ret = fn_auth(auth_str, sizeof(auth_str));
        if (g_verbose || probe_only) {
            printf("auth_string_ret=%d auth_string=\"%s\"\n", ret, (char *)auth_str);
        }
    }

    uint32_t mem_req = 0;
    ret = fn_mem_req(1 /* LHDCV5_VERSION_1 */, &mem_req);
    if (ret != 0 || mem_req == 0) {
        fprintf(stderr, "lhdcv5_util_get_mem_req failed: ret=%d mem_req=%u\n", ret, mem_req);
        return 1;
    }
    if (g_verbose || probe_only) {
        printf("mem_req=%u\n", mem_req);
    }

    HANDLE_LHDCV5_BT handle = aligned_alloc(16, (mem_req + 15) & ~15u);
    memset(handle, 0, mem_req);

    ret = fn_get_handle(1 /* LHDCV5_VERSION_1 */, handle, mem_req);
    if (ret != 0) {
        fprintf(stderr, "lhdcv5_util_get_handle failed: %d\n", ret);
        free(handle);
        return 1;
    }

    ret = fn_init(handle, sr, bits, bitrate_inx, frame_dur, mtu, interval, is_lossless, is_br128);
    if (ret != 0) {
        fprintf(stderr, "lhdcv5_util_init_encoder failed: %d\n", ret);
        if (fn_free_handle) fn_free_handle(handle);
        free(handle);
        return 1;
    }

    int32_t ll_status_ret = 0;
    if (lossless_status >= 0 && fn_set_ll_status) {
        ll_status_ret = fn_set_ll_status(handle, (uint32_t)lossless_status);
        if (g_verbose || probe_only) {
            printf("set_lossless_status(%d) -> %d\n", lossless_status, ll_status_ret);
        }
    }

    int32_t ll_raw_ret = 0;
    if (lossless_raw >= 0 && fn_set_ll_raw) {
        ll_raw_ret = fn_set_ll_raw(handle, (uint32_t)lossless_raw);
        if (g_verbose || probe_only) {
            printf("set_lossless_raw_enabled(%d) -> %d\n", lossless_raw, ll_raw_ret);
        }
    }

    uint32_t block_size = 0;
    ret = fn_block_size(handle, &block_size);
    uint32_t ll_en = 0, ll_st = 0, cur_br = 0, cur_mtu = 0;
    if (fn_get_ll_enabled) fn_get_ll_enabled(handle, &ll_en);
    if (fn_get_ll_status) fn_get_ll_status(handle, &ll_st);
    if (fn_get_br) fn_get_br(handle, &cur_br);
    if (fn_get_mtu) fn_get_mtu(handle, &cur_mtu);

    if (g_verbose || probe_only) {
        printf("block_size=%u lless_enabled=%u lless_status=%u target_bitrate=%u mtu=%u\n",
               block_size, ll_en, ll_st, cur_br, cur_mtu);
    }

    if (probe_only) {
        if (fn_free_handle) fn_free_handle(handle);
        free(handle);
        return 0;
    }

    if (!in_path || !out_path) {
        fprintf(stderr, "Missing --in or --out\n");
        if (fn_free_handle) fn_free_handle(handle);
        free(handle);
        return 2;
    }

    FILE *fin = fopen(in_path, "rb");
    if (!fin) {
        fprintf(stderr, "fopen(%s) failed: %s\n", in_path, strerror(errno));
        return 1;
    }
    fseek(fin, 0, SEEK_END);
    long pcm_total = ftell(fin);
    fseek(fin, 0, SEEK_SET);
    uint8_t *pcm_buf = malloc((size_t)pcm_total);
    if (!pcm_buf || fread(pcm_buf, 1, (size_t)pcm_total, fin) != (size_t)pcm_total) {
        fprintf(stderr, "Failed to read input PCM\n");
        return 1;
    }
    fclose(fin);

    uint32_t sample_bytes = bits / 8;
    uint32_t frame_pcm_bytes = block_size * 2 * sample_bytes;
    uint32_t num_input_frames = (uint32_t)(pcm_total / frame_pcm_bytes);

    FILE *fout = fopen(out_path, "wb");
    if (!fout) {
        fprintf(stderr, "fopen(%s) failed: %s\n", out_path, strerror(errno));
        return 1;
    }
    FILE *fmeta = meta_path ? fopen(meta_path, "w") : NULL;
    if (fmeta) {
        fprintf(fmeta, "{\n");
        fprintf(fmeta, "  \"sr\": %u, \"bits\": %u, \"bitrate_inx\": %u, \"frame_dur\": %u,\n",
                sr, bits, bitrate_inx, frame_dur);
        fprintf(fmeta, "  \"mtu\": %u, \"interval\": %u, \"is_lossless_init\": %u,\n",
                cur_mtu, interval, is_lossless);
        fprintf(fmeta, "  \"lossless_status_arg\": %d, \"lossless_status_ret\": %d,\n",
                lossless_status, ll_status_ret);
        fprintf(fmeta, "  \"lossless_raw_arg\": %d, \"lossless_raw_ret\": %d,\n",
                lossless_raw, ll_raw_ret);
        fprintf(fmeta, "  \"block_size\": %u, \"frame_pcm_bytes\": %u, \"input_frames\": %u,\n",
                block_size, frame_pcm_bytes, num_input_frames);
        fprintf(fmeta, "  \"calls\": [\n");
    }

    uint8_t out_buf[8192];
    uint32_t total_written = 0;

    for (uint32_t idx = 0; idx < num_input_frames; idx++) {
        uint32_t written = 0;
        uint32_t out_frames = 0;
        uint8_t *frame_ptr = pcm_buf + (size_t)idx * frame_pcm_bytes;

        ret = fn_process(handle, frame_ptr, frame_pcm_bytes,
                         out_buf, sizeof(out_buf), &written, &out_frames);
        if (ret != 0) {
            fprintf(stderr, "lhdcv5_util_enc_process failed at frame %u: %d\n", idx, ret);
            return 1;
        }

        if (vbr_mode == 1 && fn_vbr) {
            fn_vbr(handle, (sr == 96000) ? 1 : 0);
        } else if (vbr_mode == 2 && fn_vbr_plus) {
            fn_vbr_plus(handle, (sr == 96000) ? 1 : 0);
        }

        if (written > 0) {
            fwrite(out_buf, 1, written, fout);
        }

        uint32_t br_after = 0, ll_en_after = 0, ll_st_after = 0;
        if (fn_get_br) fn_get_br(handle, &br_after);
        if (fn_get_ll_enabled) fn_get_ll_enabled(handle, &ll_en_after);
        if (fn_get_ll_status) fn_get_ll_status(handle, &ll_st_after);

        if (fmeta) {
            fprintf(fmeta,
                    "    {\"call_idx\": %u, \"offset\": %u, \"written\": %u, \"out_frames\": %u, "
                    "\"target_bitrate\": %u, \"lless_enabled\": %u, \"lless_status\": %u, \"head_hex\": \"",
                    idx, total_written, written, out_frames, br_after, ll_en_after, ll_st_after);
            uint32_t preview = written < 16 ? written : 16;
            for (uint32_t b = 0; b < preview; b++) {
                fprintf(fmeta, "%02x", out_buf[b]);
            }
            fprintf(fmeta, "\"}%s\n", (idx + 1 < num_input_frames) ? "," : "");
        }
        total_written += written;
    }

    if (fmeta) {
        fprintf(fmeta, "  ],\n  \"total_written\": %u\n}\n", total_written);
        fclose(fmeta);
    }

    fclose(fout);
    free(pcm_buf);
    if (fn_free_handle) fn_free_handle(handle);
    free(handle);
    return 0;
}
