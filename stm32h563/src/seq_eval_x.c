/* seq_eval_x.c: the seqx image's own copy of the evaluator (seq_eval.c), for the result writer (seq_result.c,
 * seq_cap_json.c). Built with SEQ_EVAL_X (the Makefile), which renames its functions (seq_prog.h): one W25Q
 * image never calls into another (xip_image.h). */
#include "seq_eval.c"
