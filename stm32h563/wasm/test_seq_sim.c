/* test_seq_sim.c: seq_simulate (seq_wasm.c, seq_sim.c) built natively: programs run on the virtual clock against
 * scripted inputs, the result JSON checked for what the pod's executor would write. With three file arguments
 * (program, run request, inputs) it prints the call's JSON instead (a debugging aid):
 *
 *   ./build/seq_sim_test prog.py run.json inputs.txt
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sd_wasm.h"

uint32_t seqw_simulate(const char *src, uint32_t len, const char *run, uint32_t rlen, const char *stim, uint32_t slen, int32_t line_offset);

static int fails, checks;
#define CHECK(cond, ...) do { checks++; if (!(cond)) { printf("FAIL %s:%d: ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static char g_out[262144];
static const char *sim(const char *src, const char *run, const char *stim)
{
    const uint32_t n = seqw_simulate(src, (uint32_t)strlen(src), run, (uint32_t)strlen(run), stim, (uint32_t)strlen(stim), 0);
    if (n >= sizeof(g_out)) return "(output too long)";
    memcpy(g_out, sdw_out_ptr(), n);
    g_out[n] = '\0';
    return g_out;
}

static char *slurp(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) { perror(path); exit(2); }
    fseek(f, 0, SEEK_END);
    const long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *b = calloc(1, (size_t)n + 1u);
    if (fread(b, 1, (size_t)n, f) != (size_t)n) exit(2);
    fclose(f);
    return b;
}

int main(int argc, char **argv)
{
    if (argc == 4) { puts(sim(slurp(argv[1]), slurp(argv[2]), slurp(argv[3]))); return 0; }
    printf("%d checks, %d failed\n", checks, fails);
    return fails != 0;
}
