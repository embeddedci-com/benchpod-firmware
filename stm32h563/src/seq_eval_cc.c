/* seq_eval_cc.c: the sequence compiler image's own copy of the evaluator (seq_eval.c), for constant
 * folding. Built with SEQ_EVAL_CC (the Makefile), which renames its functions (seq_prog.h): the
 * planner image holds seq_eval.c, and one W25Q image never calls into the other (xip_image.h). */
#include "seq_eval.c"
