/* libscpi's settings for error.c only (the Makefile builds it with SCPI_USER_CONFIG): SCPI_ErrorTranslate keeps the
   short list (the codes libscpi pushes) plus the five of its full list the firmware pushes (scpi_server.c). The other
   ~100 texts of the full list are never pushed, so they are left out (3.3 KB of flash). Every other file still sees
   the full list's codes (USE_FULL_ERROR_LIST=1 in the Makefile). Add a code here when scpi_server.c starts
   pushing one of the full list (else it reads "Unknown error"). */
#ifndef SCPI_USER_CONFIG_H
#define SCPI_USER_CONFIG_H

#undef USE_FULL_ERROR_LIST
#define USE_FULL_ERROR_LIST 0
#define USE_USER_ERROR_LIST 1
#define LIST_OF_USER_ERRORS \
    X(SCPI_ERROR_DATA_OUT_OF_RANGE,  -222, "Data out of range") \
    X(SCPI_ERROR_SETTINGS_CONFLICT,  -221, "Settings conflict") \
    X(SCPI_ERROR_HARDWARE_ERROR,     -240, "Hardware error") \
    X(SCPI_ERROR_HARDWARE_MISSING,   -241, "Hardware missing") \
    X(SCPI_ERROR_DEVICE_ERROR,       -300, "Device specific error")

#endif
