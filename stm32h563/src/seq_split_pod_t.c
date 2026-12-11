/* seq_split_pod_t.c: the seqt image's own copy of seq_split_pod.c, the pod's split of a timeline's items (seq_tl.c).
 * Built with SEQ_EVAL_T (the Makefile: the static split's and the frame helpers' seqt copies, seq_split.h), renamed
 * here; its plan state is the resident seq_pod_plan both copies share. Sensor faults stay best effort: the sensor
 * manager's split helpers are the seqp image's. */
#define SEQ_SPLIT_POD_X 1
#define seq_pod_pin_before    seq_pod_pin_before_x
#define seq_pod_split_session seq_pod_split_session_x
#define seq_pod_split_prep    seq_pod_split_prep_x
#include "seq_tl.h"
#include "seq_split_pod.c"
