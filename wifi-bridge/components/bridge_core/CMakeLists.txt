# Pure C core (protocol codec, forwarding rules, helpers): no ESP-IDF APIs, host-tested in test/.
idf_component_register(SRCS "bwp.c" "l2fwd.c" "cable.c" "mode_plan.c" "mat.c" "bridge_util.c" "hmac_sha256.c" "pairing.c" "bwp_crypto.c" "fwsig.c" "lms.c" "bwp_id.c"
                       INCLUDE_DIRS "include"
                       REQUIRES monocypher)
