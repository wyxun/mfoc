# MFOC library sources; the target supplies the Port and interrupt entry.
MFOC_ROOT ?= mfoc
MFOC_INDUCTANCE_SRC = $(MFOC_ROOT)/identification/src/inductance
MFOC_INCLUDE_DIRS = $(MFOC_ROOT) $(MFOC_ROOT)/include                          \
    $(MFOC_ROOT)/math/include                                                \
    $(MFOC_ROOT)/control/include $(MFOC_ROOT)/core/include                     \
    $(MFOC_ROOT)/motor/include $(MFOC_ROOT)/port/include                       \
    $(MFOC_ROOT)/position/include $(MFOC_ROOT)/identification/include
MFOC_COMMISSIONING_ENABLE ?= 0
mfoc_comm_selected := $(strip $(MFOC_COMMISSIONING_ENABLE))
MFOC_INCLUDES = $(addprefix -I,$(MFOC_INCLUDE_DIRS)) \
    -DMFOC_MAKE_COMMISSIONING=$(mfoc_comm_selected)

ifneq ($(strip $(MFOC_MOTOR_CONFIG)),)
    # Keep the path in one argument, including spaces on Windows.
    MFOC_MOTOR_CONFIG_NORMALIZED := $(subst \,/,$(MFOC_MOTOR_CONFIG))
    ifeq ($(or $(filter /%,$(firstword $(MFOC_MOTOR_CONFIG_NORMALIZED))),$(findstring :/,$(firstword $(MFOC_MOTOR_CONFIG_NORMALIZED)))),)
        MFOC_MOTOR_CONFIG_PATH := $(CURDIR)/$(MFOC_MOTOR_CONFIG_NORMALIZED)
    else
        MFOC_MOTOR_CONFIG_PATH := $(MFOC_MOTOR_CONFIG_NORMALIZED)
    endif
    MFOC_MOTOR_CONFIG_FLAGS = -DMFOC_MOTOR_CONFIG="\"$(MFOC_MOTOR_CONFIG_PATH)\""
endif

MFOC_SOURCES = $(MFOC_ROOT)/math/src/mfoc_numeric.c                              \
    $(MFOC_ROOT)/math/src/mfoc_angle.c                                          \
    $(MFOC_ROOT)/math/src/mfoc_trig.c                                           \
    $(MFOC_ROOT)/math/src/mfoc_math.c                                           \
    $(MFOC_ROOT)/math/src/mfoc_transform.c                                      \
    $(MFOC_ROOT)/control/src/mfoc_modulation.c                                  \
    $(MFOC_ROOT)/control/src/mfoc_pi.c                                          \
    $(MFOC_ROOT)/core/src/mfoc_core.c                                           \
    $(MFOC_ROOT)/motor/src/mfoc_motor.c                                         \
    $(MFOC_ROOT)/motor/src/mfoc_sensorless_start.c                              \
    $(MFOC_ROOT)/motor/src/mfoc_openloop.c                                      \
    $(MFOC_ROOT)/motor/src/mfoc_feedback.c                                      \
    $(MFOC_ROOT)/identification/src/mfoc_identification.c                       \
    $(MFOC_ROOT)/identification/src/mfoc_identification_rs.c                    \
    $(MFOC_INDUCTANCE_SRC)/mfoc_identification_inductance.c                     \
    $(MFOC_INDUCTANCE_SRC)/mfoc_identification_inductance_timing.c              \
    $(MFOC_ROOT)/identification/src/mfoc_identification_flux.c                  \
    $(MFOC_ROOT)/identification/src/mfoc_identification_rotation.c              \
    $(MFOC_ROOT)/identification/src/mfoc_identification_inertia.c               \
    $(MFOC_ROOT)/position/src/mfoc_encoder.c                                    \
    $(MFOC_ROOT)/position/src/mfoc_hall.c                                       \
    $(MFOC_ROOT)/position/src/mfoc_smo.c                                        \
    $(MFOC_ROOT)/position/src/mfoc_flux.c                                       \
    $(MFOC_ROOT)/position/src/mfoc_ekf.c                                        \
    $(MFOC_ROOT)/position/src/mfoc_hfi.c

MFOC_INCLUDE_DIRS += $(MFOC_ROOT)/commissioning/include
ifeq ($(mfoc_comm_selected),1)
MFOC_SOURCES += $(MFOC_ROOT)/commissioning/src/mfoc_comm_current.c \
    $(MFOC_ROOT)/commissioning/src/mfoc_comm_encoder.c \
    $(MFOC_ROOT)/commissioning/src/mfoc_comm_hall.c \
    $(MFOC_ROOT)/commissioning/src/mfoc_comm_pulse.c \
    $(MFOC_ROOT)/commissioning/src/mfoc_comm_sweep.c
else ifneq ($(mfoc_comm_selected),0)
$(error MFOC_COMMISSIONING_ENABLE must be 0 or 1)
endif
